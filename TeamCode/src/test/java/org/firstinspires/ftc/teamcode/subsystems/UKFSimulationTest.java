package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Local JVM tests for {@link UKF}, driven through {@link UKFSimulationHarness}.
 * Run from Android Studio with the green arrow next to the class or any test method.
 */
public class UKFSimulationTest {

    private static final int CYCLES = 200;
    private static final double DT = 0.05;
    private static final long[] SEEDS = {1L, 7L, 42L, 1234L, 98765L};

    /** Full logged run (same as the harness main); open the Run panel to read the per-cycle log. */
    @Test
    public void fullyLoggedRunReachesTarget() {
        UKFSimulationHarness.Result r = UKFSimulationHarness.run(CYCLES, DT, 42L, System.out);
        assertTrue("robot should end within 5 cm of target, was " + r.truthDistanceToTarget(),
                r.truthDistanceToTarget() < 0.05);
    }

    /** The filter should beat the raw sensors and the robot should arrive, across several seeds. */
    @Test
    public void filterBeatsRawSensorsAndReachesTargetAcrossSeeds() {
        for (long seed : SEEDS) {
            UKFSimulationHarness.Result r = UKFSimulationHarness.run(CYCLES, DT, seed, null);
            String tag = "seed " + seed + ": ";

            assertTrue(tag + "estimate position RMS " + r.rmsPosErrorEst
                            + " should be under half the raw odometry RMS " + r.rmsPosErrorMeas,
                    r.rmsPosErrorEst < 0.5 * r.rmsPosErrorMeas);
            assertTrue(tag + "estimate heading RMS " + r.rmsHeadingErrorEst
                            + " should be under half the raw heading RMS " + r.rmsHeadingErrorMeas,
                    r.rmsHeadingErrorEst < 0.5 * r.rmsHeadingErrorMeas);
            assertTrue(tag + "robot should end within 5 cm of target, was "
                    + r.truthDistanceToTarget(), r.truthDistanceToTarget() < 0.05);
            assertEquals(tag + "final estimate X", r.truthX, r.finalEstimate.x, 0.05);
            assertEquals(tag + "final estimate Y", r.truthY, r.finalEstimate.y, 0.05);
        }
    }

    /** The filter's covariance must stay symmetric with a positive diagonal. */
    @Test
    public void covarianceStaysSymmetricAndPositive() {
        UKFSimulationHarness.Result r = UKFSimulationHarness.run(CYCLES, DT, 42L, null);
        double[][] p = r.finalEstimate.covariance;
        for (int i = 0; i < 3; i++) {
            assertTrue("P[" + i + "][" + i + "] should be positive", p[i][i] > 0);
            for (int j = 0; j < 3; j++) {
                assertEquals("P should be symmetric at " + i + "," + j, p[i][j], p[j][i], 1e-12);
            }
        }
    }

    /** Motor powers stay within [-1, 1] and obey the mecanum constraint FL + FR = RL + RR. */
    @Test
    public void motorCommandsStayInRangeAndMecanumConsistent() {
        // Target off to the side and rotated, so forward, strafe and turn are all exercised.
        UKF ukf = new UKF(0, 0, 0, 0.5, 0.7, Math.toRadians(120), null);
        for (int k = 0; k < 50; k++) {
            ukf.ingest(new UKF.SensorReading(k * DT, 0.01 * k, -0.02 * k, 0.03 * k));
            UKF.MotorCommands c = ukf.getMotorCommands();
            for (double p : new double[]{c.frontLeft, c.frontRight, c.rearLeft, c.rearRight}) {
                assertTrue("power out of range: " + p, p >= -1.0 && p <= 1.0);
            }
            assertEquals("FL + FR must equal RL + RR",
                    c.frontLeft + c.frontRight, c.rearLeft + c.rearRight, 1e-12);
        }
    }

    /** mecanumForward/Strafe/Rotate fed into driveMecanum's formulas reproduce the wheel powers. */
    @Test
    public void mecanumDecompositionMatchesDriveMecanum() {
        UKF ukf = new UKF(0, 0, 0, 0.4, -0.6, Math.toRadians(-45), null);
        ukf.ingest(new UKF.SensorReading(0.0, 0, 0, 0));
        UKF.MotorCommands c = ukf.getMotorCommands();
        double f = c.mecanumForward();
        double s = c.mecanumStrafe();
        double r = c.mecanumRotate();
        // drive.driveMecanum: FL = f+s+r, FR = f-s-r, BL = f-s+r, BR = f+s-r.
        assertEquals("FL", c.frontLeft, f + s + r, 1e-12);
        assertEquals("FR", c.frontRight, f - s - r, 1e-12);
        assertEquals("RL", c.rearLeft, f - s + r, 1e-12);
        assertEquals("RR", c.rearRight, f + s - r, 1e-12);
        // Target is behind-right with a clockwise turn: forward > 0 (x=0.4), strafe right, rotate CW.
        assertTrue("should drive forward", f > 0);
        assertTrue("should strafe right (target y < 0)", s > 0);
        assertTrue("should rotate clockwise (target heading < 0)", r > 0);
    }

    /** A target straight to the left is reached by strafing, without turning to face it. */
    @Test
    public void pureStrafeReachesTargetWithoutTurning() {
        for (long seed : SEEDS) {
            UKFSimulationHarness.Result r =
                    UKFSimulationHarness.run(CYCLES, DT, seed, 0.0, 0.8, 0.0, null);
            String tag = "seed " + seed + ": ";
            assertTrue(tag + "should end within 5 cm of target, was " + r.truthDistanceToTarget(),
                    r.truthDistanceToTarget() < 0.05);
            assertTrue(tag + "heading should never change by more than 5 deg while strafing, was "
                            + Math.toDegrees(r.maxAbsHeadingChange),
                    r.maxAbsHeadingChange < Math.toRadians(5.0));
        }
    }

    /** Translating diagonally while turning 90 deg reaches both the position and the heading. */
    @Test
    public void diagonalMoveWithTurnReachesPose() {
        for (long seed : SEEDS) {
            UKFSimulationHarness.Result r = UKFSimulationHarness.run(
                    CYCLES, DT, seed, 0.8, -0.6, Math.toRadians(90), null);
            String tag = "seed " + seed + ": ";
            assertTrue(tag + "should end within 5 cm of target, was " + r.truthDistanceToTarget(),
                    r.truthDistanceToTarget() < 0.05);
            assertTrue(tag + "final heading should be within 5 deg of 90, error was "
                            + Math.toDegrees(r.truthHeadingErrorToTarget()),
                    Math.abs(r.truthHeadingErrorToTarget()) < Math.toRadians(5.0));
            assertTrue(tag + "estimate position RMS " + r.rmsPosErrorEst
                            + " should be under half the raw odometry RMS " + r.rmsPosErrorMeas,
                    r.rmsPosErrorEst < 0.5 * r.rmsPosErrorMeas);
        }
    }

    /** The closed-form motion model matches fine numerical integration, strafe included. */
    @Test
    public void motionModelMatchesNumericalIntegration() {
        double[] start = {0.3, -0.2, Math.toRadians(40)};
        double vx = 0.6, vy = -0.4, omega = 1.3, dt = 0.5;
        double[] exact = UKF.motionModel(start, vx, vy, omega, dt);

        double[] s = start.clone();
        int steps = 100000;
        double h = dt / steps;
        for (int k = 0; k < steps; k++) {
            double c = Math.cos(s[2]);
            double sn = Math.sin(s[2]);
            s[0] += (vx * c - vy * sn) * h;
            s[1] += (vx * sn + vy * c) * h;
            s[2] += omega * h;
        }
        assertEquals("X", s[0], exact[0], 1e-5);
        assertEquals("Y", s[1], exact[1], 1e-5);
        assertEquals("theta", UKF.wrapAngle(s[2]), exact[2], 1e-9);

        // Pure strafe left while facing +Y (90 deg) must move the robot toward -X.
        double[] moved = UKF.motionModel(new double[]{0, 0, Math.PI / 2}, 0, 1.0, 0, 1.0);
        assertEquals("strafe-left X", -1.0, moved[0], 1e-12);
        assertEquals("strafe-left Y", 0.0, moved[1], 1e-12);
    }

    /** Once arrived the robot stays stopped inside ARRIVAL_RELEASE and resumes only beyond it. */
    @Test
    public void arrivalLatchHoldsUntilReleaseDistance() {
        UKF ukf = new UKF(0, 0, 0, null);
        double t = 0;
        // Phase 1: readings sit on the target, so the robot must arrive and stop.
        for (int k = 0; k < 200; k++, t += DT) {
            ukf.ingest(new UKF.SensorReading(t, UKF.TARGET_DISTANCE, 0, 0));
        }
        assertStopped("on target", ukf.getMotorCommands());

        // Phase 2: drift past the tolerance but inside the release distance; it must stay stopped.
        double inside = UKF.TARGET_DISTANCE + 0.5 * (UKF.ARRIVAL_TOLERANCE + UKF.ARRIVAL_RELEASE);
        for (int k = 0; k < 200; k++, t += DT) {
            ukf.ingest(new UKF.SensorReading(t, inside, 0, 0));
            assertStopped("inside release distance (cycle " + k + ")", ukf.getMotorCommands());
        }

        // Phase 3: drift well beyond the release distance; it must drive again.
        double outside = UKF.TARGET_DISTANCE + 3 * UKF.ARRIVAL_RELEASE;
        boolean moved = false;
        for (int k = 0; k < 200 && !moved; k++, t += DT) {
            ukf.ingest(new UKF.SensorReading(t, outside, 0, 0));
            moved = ukf.getMotorCommands().frontLeft != 0.0;
        }
        assertTrue("robot should resume driving beyond ARRIVAL_RELEASE", moved);
    }

    private static void assertStopped(String when, UKF.MotorCommands c) {
        assertEquals(when + ": FL", 0.0, c.frontLeft, 0.0);
        assertEquals(when + ": FR", 0.0, c.frontRight, 0.0);
        assertEquals(when + ": RL", 0.0, c.rearLeft, 0.0);
        assertEquals(when + ": RR", 0.0, c.rearRight, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsTimestampsGoingBackwards() {
        UKF ukf = new UKF(0, 0, 0, null);
        ukf.ingest(new UKF.SensorReading(1.0, 0, 0, 0));
        ukf.ingest(new UKF.SensorReading(0.5, 0, 0, 0));
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonFiniteSensorReadings() {
        UKF ukf = new UKF(0, 0, 0, null);
        ukf.ingest(new UKF.SensorReading(0.0, Double.NaN, 0, 0));
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonFiniteTargetPose() {
        new UKF(0, 0, 0, Double.NaN, 0, 0, null);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonPositiveSimulationTimestep() {
        UKFSimulationHarness.run(10, 0, 42L, null);
    }

    @Test
    public void headingUpdateHandlesWrapBoundary() {
        UKF ukf = new UKF(0, 0, Math.toRadians(179));
        ukf.ingest(new UKF.SensorReading(0, 0, 0, Math.toRadians(-179)));
        double error = UKF.wrapAngle(ukf.getEstimate().theta - Math.PI);
        assertTrue("heading estimate should stay near +/-180 degrees",
                Math.abs(error) < Math.toRadians(2));
    }
}
