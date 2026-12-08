package org.firstinspires.ftc.teamcode.subsystems;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;
public class intake {
    // Shared with the autons so every OpMode spins the intake the same way.
    public static final DcMotorSimple.Direction MOTOR_DIRECTION =
            DcMotorSimple.Direction.REVERSE;

    // TODO: confirm servo travel, direction, and safe endpoints on the installed intake ramp.
    private static final double RAMP_FOLDED_DOWN_DEGREES = 0.0;
    private static final double RAMP_FOLDED_UP_DEGREES = 90.0;

    private final DcMotor intakeMotor;
    private final Servo rampServo;

    public intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(
                DcMotor.class,
                lancersBotConfig.INTAKE_MOTOR
        );
        intakeMotor.setDirection(MOTOR_DIRECTION);
        intakeMotor.setPower(0);

        rampServo = hardwareMap.get(Servo.class, lancersBotConfig.INTAKE_RAMP);
        foldUp();
    }

    public void setIntakePower(double power) {
        intakeMotor.setPower(Math.max(-0.8, Math.min(0.8, power)));
    }

    public void foldDown() {
        rampServo.setPosition(degreesToServoPosition(RAMP_FOLDED_DOWN_DEGREES));
    }

    public void foldUp() {
        rampServo.setPosition(degreesToServoPosition(RAMP_FOLDED_UP_DEGREES));
    }

    private double degreesToServoPosition(double degrees) {
        return degrees / 180.0;
    }

    public void stop() {
        intakeMotor.setPower(0);
    }
}
