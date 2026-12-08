package org.firstinspires.ftc.teamcode.subsystems;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class drive {
    // TODO: verify all motor directions by testing each wheel on blocks before driving.
    public static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION =
            DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction REAR_LEFT_DIRECTION =
            DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction REAR_RIGHT_DIRECTION =
            DcMotorSimple.Direction.REVERSE;

    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;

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
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);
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

    public void stop() {
        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backLeftMotor.setPower(0);
        backRightMotor.setPower(0);
    }
}
