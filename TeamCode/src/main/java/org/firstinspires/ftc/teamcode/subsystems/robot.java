package org.firstinspires.ftc.teamcode.subsystems;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;

public class robot {
    // Pinpoint's X/Y encoder channels measure forward/strafe travel; offsets are sensor
    // locations relative to the robot rotation center, not extra robot-control hardware.
    // TODO: verify these Pinpoint encoder offsets and directions against the final mounting.
    public static final double PINPOINT_X_OFFSET_IN = 6.965131384181226;
    public static final double PINPOINT_Y_OFFSET_IN = 2.955430999515564;
    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_X_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_Y_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    public final drive drive;

    // Pose handed from auton to teleop. Save the current path pose every auton loop.
    public static double odoX = 0.0;
    public static double odoY = 0.0;
    public static double odoH = 90.0;
    public static boolean poseSaved = false;

    /** Call from an auton loop with the follower's pose (inches, degrees). */
    public static void savePose(double x, double y, double headingDegrees) {
        odoX = x;
        odoY = y;
        odoH = headingDegrees;
        poseSaved = true;
    }

    /**
     * Save a Pedro Pathing pose for TeleOp (field inches, heading radians -> degrees).
     * Call once per auton loop after updating the follower.
     */
    public static void savePoseFromPath(double x, double y, double headingRadians) {
        savePose(x, y, Math.toDegrees(headingRadians));
    }

    public final intake intake;
    public final outtake outtake;
    public final GoBildaPinpointDriver odo;
    private MonteCarloLocalizer monteCarloLocalizer;
    private MonteCarloLocalizer.Estimate localizedPose;
    private final HardwareMap hardwareMap;
    public final Telemetry telemetry;
    public final boolean redMode;
    public final boolean autonMode;
    public robot(
            HardwareMap hardwareMap,
            Telemetry telem,
            boolean outtakeVelocity,
            boolean redMode,
            boolean autonMode
    ) {
        this.hardwareMap = hardwareMap;
        this.redMode = redMode;
        this.autonMode = autonMode;
        telemetry = telem;
        telemetry.setMsTransmissionInterval(50);
        drive = new drive(hardwareMap);
        intake = new intake(hardwareMap);
        outtake = new outtake();
        outtake.init(hardwareMap);
        outtake.setFlywheelEnabled(outtakeVelocity);
        odo = hardwareMap.get(GoBildaPinpointDriver.class, lancersBotConfig.PINPOINT);
        odo.setOffsets(PINPOINT_X_OFFSET_IN, PINPOINT_Y_OFFSET_IN, DistanceUnit.INCH);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(PINPOINT_X_DIRECTION, PINPOINT_Y_DIRECTION);
        odo.resetPosAndIMU();
    }
    public void update() {
        odo.update();
    }

    // MonteCarlo
    public void initializeMonteCarloLocalization(
            double startX,
            double startY,
            double startHeadingDegrees
    ) {
        monteCarloLocalizer = new MonteCarloLocalizer(
                startX, startY, startHeadingDegrees);
        localizedPose = monteCarloLocalizer.getEstimate();
    }

    public MonteCarloLocalizer.Estimate updateLocalization(
            boolean observationValid,
            double landmarkX,
            double landmarkY,
            double measuredBearingDeg,
            double measuredRangeIn
    ) {
        if (monteCarloLocalizer == null) {
            initializeMonteCarloLocalization(
                    getRawRobotX(), getRawRobotY(), getRawHeading());
        }
        localizedPose = monteCarloLocalizer.update(
                getRawRobotX(),
                getRawRobotY(),
                getRawHeading(),
                observationValid,
                landmarkX,
                landmarkY,
                measuredBearingDeg,
                measuredRangeIn);
        return localizedPose;
    }

    // Get Raw Odometry Data from odopod
    public double getLocalizedX() {
        return localizedPose == null ? getRawRobotX() : localizedPose.x;
    }

    public double getLocalizedY() {
        return localizedPose == null ? getRawRobotY() : localizedPose.y;
    }

    public double getLocalizedHeading() {
        return localizedPose == null ? getRawHeading() : localizedPose.headingDeg;
    }

    // Set the start coridinates/heading by creating a new POSE2D object (xy top down map from ftc imports)
    public void setStartingPose(double x, double y, double headingDegrees) {
        try {
            Thread.sleep(300);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        odo.setPosition(new Pose2D(
                DistanceUnit.INCH,
                x,
                y,
                AngleUnit.DEGREES,
                headingDegrees));
    }
    // lancerTeleopController (odopod hardware) -> robot object -> drive (motor hardware)
    public void driveMecanum(double forward, double strafe, double rotate) {
        drive.driveMecanum(forward, strafe, rotate);
    }

    // lancerTeleopController (set number) -> robot object -> intake object
    public void setIntakePower(double power) {
        intake.setIntakePower(power);
    }

    // lancerTeleopController (command to) -> robot object -> intake object
    public void foldIntakeRampDown() {
        intake.foldDown();
    }

    // lancerTeleopController (command to) -> robot object -> intake object
    public void foldIntakeRampUp() {
        intake.foldUp();
    }

    /** Fused MCL pose when localization is initialized; otherwise raw Pinpoint position. */
    // THIS IS FOR MONTECARLO CODE
    public double getRobotX() {
        return getLocalizedX();
    }

    public double getRobotY() {
        return getLocalizedY();
    }

    public double getHeading() {
        return getLocalizedHeading();
    }

    /** Raw Pinpoint pose, before particle-filter fusion. */
    public double getRawRobotX() {
        return odo.getPosX(DistanceUnit.INCH);
    } // returning RAW current X-Value

    public double getRawRobotY() {
        return odo.getPosY(DistanceUnit.INCH);
    } // returning RAW current Y-Value

    public double getRawHeading() {
        return odo.getHeading(AngleUnit.DEGREES);
    } // returning RAW current Heading

    // Stops all system objects
    public void stop() {
        drive.stop();
        intake.stop();
        outtake.stop();
    }


    public void addTelemetry() {
        telemetry.addLine("----------------");
        telemetry.addData("Pinpoint raw X/Y (in)", "%.2f / %.2f",
                getRawRobotX(), getRawRobotY());
        telemetry.addData("Pinpoint raw heading (deg)", "%.2f", getRawHeading());
        if (localizedPose != null) {
            telemetry.addData("MCL pose X/Y (in)", "%.2f / %.2f",
                    localizedPose.x, localizedPose.y);
            telemetry.addData("MCL heading (deg)", "%.2f", localizedPose.headingDeg);
            telemetry.addData("MCL stddev X/Y/H", "%.1f / %.1f in, %.1f deg",
                    localizedPose.standardDeviationXIn,
                    localizedPose.standardDeviationYIn,
                    localizedPose.standardDeviationHeadingDeg);
            telemetry.addData("MCL tag observation this loop",
                    localizedPose.observationProcessed);
            telemetry.addData("MCL tag updates accepted/rejected",
                    localizedPose.acceptedObservations + " / "
                            + localizedPose.rejectedObservations);
        }
        outtake.addTelemetry(telemetry);
        telemetry.addLine("----------------");
    }

    public void sendTelemetry() {
        addTelemetry();
    }
    public HardwareMap getHardwareMap() {
        return hardwareMap;
    }
}
