package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;
import org.firstinspires.ftc.teamcode.subsystems.outtake;

@TeleOp(name = "flywheelPIDFTuner", group = "tests")
public class outtakeTuner extends OpMode {

    private DcMotorEx flywheelMotor;
    private double targetVelocity = 1260.0;
    private double maxVelocity;
    private double p = outtake.FLYWHEEL_P;
    private double f = outtake.FLYWHEEL_F;

    private final double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001};
    private int stepIndex = 1;

    @Override
    public void init() {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, lancersBotConfig.FLYWHEEL_MOTOR);
        configureMotor(flywheelMotor);
        maxVelocity = flywheelMotor.getMotorType().getMaxRPM()
                * flywheelMotor.getMotorType().getTicksPerRev() / 60.0;
        telemetry.addLine("Init complete. Tuning the single flywheel.");
    }

    private void configureMotor(DcMotorEx motor) {
        motor.setDirection(outtake.FLYWHEEL_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(0.0);
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            targetVelocity = targetVelocity == 1260.0 ? 1080.0 : 1260.0;
        }
        if (gamepad1.aWasPressed()) {
            targetVelocity = maxVelocity;
        }
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            f -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            f += stepSizes[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()) {
            p += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            p -= stepSizes[stepIndex];
        }

        flywheelMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0.0, 0.0, f));
        flywheelMotor.setVelocity(targetVelocity);

        telemetry.addData("Flywheel", "Single shooter");
        telemetry.addData("Target velocity (ticks/s)", "%.2f", targetVelocity);
        telemetry.addData("Configured max velocity", "%.2f", maxVelocity);
        telemetry.addData("Current velocity", "%.2f", flywheelMotor.getVelocity());
        telemetry.addData("Error", "%.2f", targetVelocity - flywheelMotor.getVelocity());
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", p);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", f);
        telemetry.addData("Step size", "%.4f (B button)", stepSizes[stepIndex]);
        telemetry.addLine("Y toggles 1080/1260; A selects max velocity.");
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheelMotor.setPower(0.0);
    }
}
