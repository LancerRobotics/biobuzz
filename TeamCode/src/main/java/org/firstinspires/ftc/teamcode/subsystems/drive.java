package org.firstinspires.ftc.teamcode.subsystems;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class drive {
    // TODO: With the robot safely raised, run Pedro's Mecanum Tuner and confirm each named
    // wheel spins in the indicated forward direction; update these four values if the test
    // disagrees. Then command forward, strafe-right, and counter-clockwise rotation at low
    // power, one at a time, and confirm the chassis moves in the documented direction.
    // Record the tested motor port, wheel location, configured direction, and result here.
    public static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction REAR_LEFT_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction REAR_RIGHT_DIRECTION =
            DcMotorSimple.Direction.FORWARD;

    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;

    // Heading is read in degrees from Pinpoint's IMU. Positive drive rotation follows this
    // project's documented clockwise motor convention; Pinpoint heading is CCW-positive.
    public static final double HEADING_HOLD_KP = 0.018;
    public static final double HEADING_HOLD_MAX_CORRECTION = 0.25;
    public static final double HEADING_HOLD_MIN_TRANSLATION = 0.08;
    public static final double HEADING_HOLD_ROTATION_DEADBAND = 0.05;
    public static final double HEADING_HOLD_ERROR_DEADBAND_DEG = 0.5;
    // TODO: Tune HEADING_HOLD_KP and MAX_CORRECTION on the robot at low speed. On a clear,
    // flat tile, note raw Pinpoint heading, drive forward and strafe for a measured distance,
    // and compare the final heading. If correction moves heading farther from the target,
    // reverse the sign in driveMecanumWithHeading. Increase Kp gradually until heading stays
    // steady without oscillation; raise the cap only if it cannot correct mild drift. Verify
    // right-stick turns still work, then release rotation while translating and verify the
    // robot holds the new angle across the +/-180 degree wrap. Repeat at normal speed/load.
    private boolean headingHoldActive;
    private double headingHoldTargetDegrees;
    private double lastHeadingErrorDegrees;
    private double lastHeadingCorrection;

    public drive() {
    }
    public drive(HardwareMap hardwareMap) {
        init(hardwareMap);
    }
    public void init(HardwareMap hardwareMap) {
        frontLeftMotor = hardwareMap.get(DcMotor.class, lancersBotConfig.FRONT_LEFT_MOTOR);
        frontRightMotor = hardwareMap.get(DcMotor.class, lancersBotConfig.FRONT_RIGHT_MOTOR);
        backLeftMotor = hardwareMap.get(DcMotor.class, lancersBotConfig.REAR_LEFT_MOTOR);
        backRightMotor = hardwareMap.get(DcMotor.class, lancersBotConfig.REAR_RIGHT_MOTOR);
        // Keep TeleOp's motor setup identical to Pedro Pathing's MecanumConfig.
        frontLeftMotor.setDirection(FRONT_LEFT_DIRECTION);
        frontRightMotor.setDirection(FRONT_RIGHT_DIRECTION);
        backLeftMotor.setDirection(REAR_LEFT_DIRECTION);
        backRightMotor.setDirection(REAR_RIGHT_DIRECTION);

        // TODO: For drive PIDF, use a dedicated encoder-velocity tuning OpMode with the
        // robot on blocks and all four wheel encoders reporting velocity. Tune one motor at
        // a time at several target speeds (including the speed used in autonomous), starting
        // with P and adding F for steady-state speed error; use D only to control overshoot.
        // Record battery voltage, target/measured ticks per second, and final P/I/D/F per motor.
        // Do not copy the flywheel PIDF gains: drivetrain motors and gearing differ. PIDF
        // tuning requires RUN_USING_ENCODER/velocity control; this class currently commands
        // open-loop setPower, so applying velocity PIDF values here would have no effect.

        // Reduce coasting after releasing the sticks and at OpMode shutdown.
        frontLeftMotor.setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
    }
    /**
     * Drives with inputs in field coordinates: forward is +X and strafe is +Y.
     * Heading is radians, counter-clockwise positive; motor strafe remains positive right.
     */
    public void driveFieldRel(
            double fieldForward,
            double fieldStrafe,
            double rotate,
            double headingRadians
    ) {
        double cos = Math.cos(headingRadians);
        double sin = Math.sin(headingRadians);
        double robotForward = fieldForward * cos + fieldStrafe * sin;
        double robotStrafeRight = fieldForward * sin - fieldStrafe * cos;
        driveMecanum(robotForward, robotStrafeRight, rotate);
    }

    public void driveMecanum(double forward, double strafe, double rotate) {
        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;
        double maxPower = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                        Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
                )
        );

        frontLeftMotor.setPower(frontLeftPower / maxPower);
        frontRightMotor.setPower(frontRightPower / maxPower);
        backLeftMotor.setPower(backLeftPower / maxPower);
        backRightMotor.setPower(backRightPower / maxPower);
    }

    /**
     * TeleOp drive with IMU heading hold. Manual rotation always wins; when rotation is
     * released, the current heading becomes the new hold target while translating.
     */
    public void driveMecanumWithHeading(
            double forward,
            double strafe,
            double rotate,
            double headingDegrees
    ) {
        boolean manualRotation = Math.abs(rotate) > HEADING_HOLD_ROTATION_DEADBAND;
        boolean translating = Math.hypot(forward, strafe) > HEADING_HOLD_MIN_TRANSLATION;

        if (manualRotation) {
            // Track the robot while the driver turns, so release holds the new orientation.
            headingHoldTargetDegrees = headingDegrees;
            headingHoldActive = false;
            lastHeadingErrorDegrees = 0.0;
            lastHeadingCorrection = 0.0;
            driveMecanum(forward, strafe, rotate);
            return;
        }

        if (!translating) {
            // Do not fight the driver or external motion while the sticks are neutral.
            headingHoldActive = false;
            lastHeadingErrorDegrees = 0.0;
            lastHeadingCorrection = 0.0;
            driveMecanum(forward, strafe, 0.0);
            return;
        }

        if (!headingHoldActive) {
            headingHoldTargetDegrees = headingDegrees;
            headingHoldActive = true;
        }

        lastHeadingErrorDegrees = wrapDegrees(headingHoldTargetDegrees - headingDegrees);
        if (Math.abs(lastHeadingErrorDegrees) <= HEADING_HOLD_ERROR_DEADBAND_DEG) {
            lastHeadingCorrection = 0.0;
        } else {
            // Pinpoint reports CCW-positive heading, while this drive API documents
            // positive rotate as clockwise, so invert the heading error at this boundary.
            lastHeadingCorrection = clip(
                    -lastHeadingErrorDegrees * HEADING_HOLD_KP,
                    -HEADING_HOLD_MAX_CORRECTION,
                    HEADING_HOLD_MAX_CORRECTION);
        }
        driveMecanum(forward, strafe, lastHeadingCorrection);
    }

    public double getHeadingHoldErrorDegrees() {
        return lastHeadingErrorDegrees;
    }

    public double getHeadingHoldCorrection() {
        return lastHeadingCorrection;
    }

    public boolean isHeadingHoldActive() {
        return headingHoldActive;
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180.0) {
            angle -= 360.0;
        }
        while (angle < -180.0) {
            angle += 360.0;
        }
        return angle;
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public void stop() {
        headingHoldActive = false;
        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backLeftMotor.setPower(0);
        backRightMotor.setPower(0);
    }
}
