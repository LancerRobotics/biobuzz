package org.firstinspires.ftc.teamcode.subsystems;

import java.io.OutputStream;
import java.io.PrintStream;
import java.util.Locale;
import java.util.Random;

/**
 * Simulation harness for {@link UKF}: a ground-truth mecanum robot is driven by the filter's own
 * motor commands (with per-wheel slip and imperfect strafing), and noisy odometry / heading
 * readings are synthesized from it. Logs everything the filter prints plus truth, measurement,
 * and error every cycle.
 *
 * <p>Run on a desktop JVM:
 * {@code java ...UKFSimulationHarness [cycles] [dtSeconds] [seed] [targetX targetY targetHeadingDeg]}.
 * Without a target, the robot drives to the UKF's default target ({@link UKF#TARGET_DISTANCE}
 * straight ahead).
 */
public final class UKFSimulationHarness {

    // Ground-truth noise (independent of the filter's Q and R, so the filter is not cheating).
    private static final double TRUE_ODOM_STD = 0.04;                    // m
    private static final double TRUE_HEADING_STD = Math.toRadians(2.5); // rad
    private static final double WHEEL_SLIP_STD = 0.03;                   // fraction of wheel speed
    /** Real mecanum rollers lose some sideways speed; the filter assumes 1.0 and must cope. */
    private static final double TRUE_STRAFE_EFFICIENCY = 0.9;
    private static final int TRUTH_SUBSTEPS = 10;

    private static final double MECANUM_K = (UKF.TRACK_WIDTH + UKF.WHEEL_BASE) / 2.0;

    private UKFSimulationHarness() {
    }

    /** Outcome of a simulation run: final truth, final estimate, and RMS errors over all cycles. */
    public static final class Result {
        public final double truthX, truthY, truthTheta;
        public final double targetX, targetY, targetHeading;
        public final UKF.Estimate finalEstimate;
        public final double rmsPosErrorEst, rmsPosErrorMeas;
        public final double rmsHeadingErrorEst, rmsHeadingErrorMeas;
        /** Largest |true heading - starting heading| seen during the run (rad). */
        public final double maxAbsHeadingChange;

        Result(double[] truth, double[] target, UKF.Estimate est, double sumPosEst,
               double sumPosMeas, double sumHdgEst, double sumHdgMeas, int n,
               double maxAbsHeadingChange) {
            truthX = truth[0];
            truthY = truth[1];
            truthTheta = truth[2];
            targetX = target[0];
            targetY = target[1];
            targetHeading = target[2];
            finalEstimate = est;
            rmsPosErrorEst = Math.sqrt(sumPosEst / n);
            rmsPosErrorMeas = Math.sqrt(sumPosMeas / n);
            rmsHeadingErrorEst = Math.sqrt(sumHdgEst / n);
            rmsHeadingErrorMeas = Math.sqrt(sumHdgMeas / n);
            this.maxAbsHeadingChange = maxAbsHeadingChange;
        }

        /** Ground-truth distance from the robot to the target position (m). */
        public double truthDistanceToTarget() {
            return Math.hypot(targetX - truthX, targetY - truthY);
        }

        /** Ground-truth heading error relative to the target heading (rad). */
        public double truthHeadingErrorToTarget() {
            return UKF.wrapAngle(targetHeading - truthTheta);
        }
    }

    public static void main(String[] args) {
        int cycles = args.length > 0 ? Integer.parseInt(args[0]) : 200;
        double dt = args.length > 1 ? Double.parseDouble(args[1]) : 0.05;
        long seed = args.length > 2 ? Long.parseLong(args[2]) : 42L;
        if (args.length > 5) {
            run(cycles, dt, seed, Double.parseDouble(args[3]), Double.parseDouble(args[4]),
                    Math.toRadians(Double.parseDouble(args[5])), System.out);
        } else {
            run(cycles, dt, seed, System.out);
        }
    }

    /** Runs to the UKF's default target; pass null for {@code out} to suppress all logging. */
    public static Result run(int cycles, double dt, long seed, PrintStream out) {
        return run(cycles, dt, seed, UKF.TARGET_DISTANCE, 0.0, 0.0, out);
    }

    /**
     * Runs from the origin (heading 0) to the given target pose (m, m, rad); pass null for
     * {@code out} to suppress all logging.
     */
    public static Result run(int cycles, double dt, long seed,
                             double targetX, double targetY, double targetHeading,
                             PrintStream out) {
        if (cycles < 1) {
            throw new IllegalArgumentException("cycles must be >= 1");
        }
        if (!Double.isFinite(dt) || dt <= 0.0) {
            throw new IllegalArgumentException("dt must be finite and > 0");
        }
        if (!Double.isFinite(targetX) || !Double.isFinite(targetY)
                || !Double.isFinite(targetHeading)) {
            throw new IllegalArgumentException("target pose values must be finite");
        }
        // Java 8 / Android API 24 compatible discard stream (OutputStream.nullOutputStream is Java 11+).
        PrintStream log = out != null ? out : new PrintStream(new OutputStream() {
            @Override
            public void write(int b) {
            }
        });
        Random rng = new Random(seed);

        double[] truth = {0.0, 0.0, 0.0};
        double[] target = {targetX, targetY, UKF.wrapAngle(targetHeading)};
        UKF ukf = new UKF(truth[0], truth[1], truth[2], target[0], target[1], target[2], out);
        double sumPosEst = 0, sumPosMeas = 0, sumHdgEst = 0, sumHdgMeas = 0;
        double maxAbsHeadingChange = 0;
        double truthHeadingChange = 0;

        double t = 0.0;
        for (int c = 0; c < cycles; c++) {
            // Advance ground truth with the motor powers currently applied.
            if (c > 0) {
                UKF.MotorCommands cmd = ukf.getMotorCommands();
                double fl = slip(cmd.frontLeft, rng);
                double fr = slip(cmd.frontRight, rng);
                double rl = slip(cmd.rearLeft, rng);
                double rr = slip(cmd.rearRight, rng);
                // Mecanum forward kinematics, with lossy strafing.
                double vx = (fl + fr + rl + rr) / 4.0;
                double vy = TRUE_STRAFE_EFFICIENCY * (-fl + fr + rl - rr) / 4.0;
                double omega = (-fl + fr - rl + rr) / (4.0 * MECANUM_K);
                double h = dt / TRUTH_SUBSTEPS;
                for (int s = 0; s < TRUTH_SUBSTEPS; s++) {
                    double cs = Math.cos(truth[2]);
                    double sn = Math.sin(truth[2]);
                    truth[0] += (vx * cs - vy * sn) * h;
                    truth[1] += (vx * sn + vy * cs) * h;
                    double headingStep = omega * h;
                    truthHeadingChange += headingStep;
                    truth[2] = UKF.wrapAngle(truth[2] + headingStep);
                }
                t += dt;
            }
            maxAbsHeadingChange = Math.max(maxAbsHeadingChange, Math.abs(truthHeadingChange));

            UKF.SensorReading reading = new UKF.SensorReading(
                    t,
                    truth[0] + TRUE_ODOM_STD * rng.nextGaussian(),
                    truth[1] + TRUE_ODOM_STD * rng.nextGaussian(),
                    UKF.wrapAngle(truth[2] + TRUE_HEADING_STD * rng.nextGaussian()));

            ukf.ingest(reading);

            UKF.Estimate est = ukf.getEstimate();
            double posErrEst = Math.hypot(est.x - truth[0], est.y - truth[1]);
            double posErrMeas = Math.hypot(reading.odomX - truth[0], reading.odomY - truth[1]);
            double hdgErrEst = Math.toDegrees(UKF.wrapAngle(est.theta - truth[2]));
            double hdgErrMeas = Math.toDegrees(UKF.wrapAngle(reading.heading - truth[2]));
            sumPosEst += posErrEst * posErrEst;
            sumPosMeas += posErrMeas * posErrMeas;
            sumHdgEst += hdgErrEst * hdgErrEst;
            sumHdgMeas += hdgErrMeas * hdgErrMeas;

            log.printf(Locale.US, "[SIM] truth:    X=%.4f  Y=%.4f  theta=%.4f%n",
                    truth[0], truth[1], truth[2]);
            log.printf(Locale.US, "[SIM] measured: X=%.4f  Y=%.4f  theta=%.4f%n",
                    reading.odomX, reading.odomY, reading.heading);
            log.printf(Locale.US, "[SIM] estimate: %s%n", est);
            log.printf(Locale.US,
                    "[SIM] error:    pos=%.4f m (meas %.4f m)  heading=%.3f deg (meas %.3f deg)%n",
                    posErrEst, posErrMeas, hdgErrEst, hdgErrMeas);
        }

        Result result = new Result(truth, target, ukf.getEstimate(),
                sumPosEst, sumPosMeas, sumHdgEst, sumHdgMeas, cycles, maxAbsHeadingChange);
        log.printf(Locale.US, "%n[SIM] DONE after %d cycles (%.2f s). Target X=%.4f Y=%.4f "
                        + "theta=%.4f; truth X=%.4f Y=%.4f theta=%.4f; estimate X=%.4f Y=%.4f%n",
                cycles, t, target[0], target[1], target[2], result.truthX, result.truthY,
                result.truthTheta, result.finalEstimate.x, result.finalEstimate.y);
        log.printf(Locale.US, "[SIM] Truth distance to target %.4f m, heading error %.3f deg, "
                        + "max heading change during run %.3f deg%n",
                result.truthDistanceToTarget(), Math.toDegrees(result.truthHeadingErrorToTarget()),
                Math.toDegrees(result.maxAbsHeadingChange));
        log.printf(Locale.US, "[SIM] RMS error: position est=%.4f m (meas %.4f m), "
                        + "heading est=%.3f deg (meas %.3f deg)%n",
                result.rmsPosErrorEst, result.rmsPosErrorMeas,
                result.rmsHeadingErrorEst, result.rmsHeadingErrorMeas);
        return result;
    }

    /** Wheel surface speed for a power, with multiplicative slip noise. */
    private static double slip(double power, Random rng) {
        return power * UKF.MAX_WHEEL_SPEED * (1.0 + WHEEL_SLIP_STD * rng.nextGaussian());
    }
}
