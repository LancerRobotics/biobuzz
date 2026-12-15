package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lancersTeleopController;
import org.firstinspires.ftc.teamcode.subsystems.outtake;
import org.firstinspires.ftc.teamcode.subsystems.robot;
import org.firstinspires.ftc.teamcode.subsystems.visionOld;

@TeleOp(name = "Lancers TeleOp Red", group = "TeleOp")
public class lancersTeleOpRed extends OpMode {

    // TODO: verify scoring-target field coordinates against the official field layout.
    private static final outtake.AimTarget GOAL =
            new outtake.AimTarget(58.0, 56.0, 88.0);
    // TODO: verify Limelight tag IDs and this scoring-cluster center on the final field setup.
    private static final visionOld.GoalTag GOAL_TAG =
            new visionOld.GoalTag("RED SCORING", 30, 33, 58.0, 72.0);

    private lancersTeleopController controller;

    @Override
    public void init() {
        controller = new lancersTeleopController(
                GOAL,
                GOAL_TAG,
                robot.odoX,
                robot.odoY,
                robot.odoH
        );

        controller.init(hardwareMap, telemetry);
    }

    @Override
    public void start() {
        controller.start();
    }

    @Override
    public void loop() {
        controller.loop(gamepad1, gamepad2);
    }

    @Override
    public void stop() {
        if (controller != null) {
            controller.stop();
        }
    }
}
