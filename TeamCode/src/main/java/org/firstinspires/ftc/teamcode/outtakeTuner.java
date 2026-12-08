package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;
import org.firstinspires.ftc.teamcode.subsystems.outtake;

@TeleOp(name = "flywheelPIDFTuner", group = "tests")
public class outtakeTuner extends OpMode {

    private DcMotorEx pollenMotor;
    private DcMotorEx nectarMotor;
    private DcMotorEx selectedMotor;

    private double pollenP = outtake.POLLEN_FLYWHEEL_P;
    private double pollenF = outtake.POLLEN_FLYWHEEL_F;
    private double nectarP = outtake.NECTAR_FLYWHEEL_P;
    private double nectarF = outtake.NECTAR_FLYWHEEL_F;
    private double targetVelocity = 1260.0;
    private double maxVelocity;
    private double p;
    private double f;

    private final double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001};
    private int stepIndex = 1;
    private boolean tuningPollen = true;
    private boolean previousSelect;

    @Override
    public void init() {
        pollenMotor = hardwareMap.get(DcMotorEx.class, lancersBotConfig.POLLEN_MOTOR);
        nectarMotor = hardwareMap.get(DcMotorEx.class, lancersBotConfig.NECTAR_MOTOR);
        configureMotor(pollenMotor);
        configureMotor(nectarMotor);
        selectMotor(true);
        telemetry.addLine("Init complete. X switches between pollen and nectar.");
    }

    private void configureMotor(DcMotorEx motor) {
        motor.setDirection(outtake.FLYWHEEL_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(0.0);
    }

    private void selectMotor(boolean pollen) {
        tuningPollen = pollen;
        selectedMotor = pollen ? pollenMotor : nectarMotor;
        p = pollen ? pollenP : nectarP;
        f = pollen ? pollenF : nectarF;
        maxVelocity = selectedMotor.getMotorType().getMaxRPM()
                * selectedMotor.getMotorType().getTicksPerRev() / 60.0;
    }

    @Override
    public void loop() {
        if (gamepad1.x && !previousSelect) {
            selectedMotor.setPower(0.0);
            if (tuningPollen) {
                pollenP = p;
                pollenF = f;
                selectMotor(false);
            } else {
                nectarP = p;
                nectarF = f;
                selectMotor(true);
            }
        }
        previousSelect = gamepad1.x;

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

        if (tuningPollen) {
            pollenP = p;
            pollenF = f;
        } else {
            nectarP = p;
            nectarF = f;
        }

        selectedMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0.0, 0.0, f));
        selectedMotor.setVelocity(targetVelocity);

        telemetry.addData("Selected flywheel", tuningPollen ? "Pollen" : "Nectar");
        telemetry.addData("Target velocity (ticks/s)", "%.2f", targetVelocity);
        telemetry.addData("Configured max velocity", "%.2f", maxVelocity);
        telemetry.addData("Current velocity", "%.2f", selectedMotor.getVelocity());
        telemetry.addData("Error", "%.2f", targetVelocity - selectedMotor.getVelocity());
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", p);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", f);
        telemetry.addData("Step size", "%.4f (B button)", stepSizes[stepIndex]);
        telemetry.addLine("Y toggles 1080/1260; A selects max velocity; X selects motor.");
        telemetry.update();
    }

    @Override
    public void stop() {
        pollenMotor.setPower(0.0);
        nectarMotor.setPower(0.0);
    }
}
