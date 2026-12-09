package org.firstinspires.ftc.teamcode.opmodes.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.UKF;
import org.firstinspires.ftc.teamcode.subsystems.robot;

@Autonomous(name = "UKF Drive Test", group = "Autonomous")
public class ukfDriveTest extends LinearOpMode {
    private static final double IN_TO_M = 0.0254;

    @Override
    public void runOpMode() {
        robot bot = new robot(hardwareMap, telemetry, false, false, true);
        UKF ukf;
        try {
            bot.update();
            ukf = new UKF(
                    bot.getRobotX() * IN_TO_M,
                    bot.getRobotY() * IN_TO_M,
                    Math.toRadians(bot.getHeading()),
                    null);

            telemetry.addLine("UKF drive test: target is 1 m straight ahead");
            telemetry.addLine("Verify wheel directions and clear the robot path before starting");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                bot.update();
                robot.savePose(bot.getRobotX(), bot.getRobotY(), bot.getHeading());
                ukf.ingest(new UKF.SensorReading(
                        getRuntime(),
                        bot.getRobotX() * IN_TO_M,
                        bot.getRobotY() * IN_TO_M,
                        Math.toRadians(bot.getHeading())));

                // Convert UKF wheel powers to driveMecanum inputs so drive motor directions
                // and the team's strafe/rotation conventions remain centralized in drive.
                UKF.MotorCommands commands = ukf.getMotorCommands();
                bot.drive.driveMecanum(
                        commands.mecanumForward(),
                        commands.mecanumStrafe(),
                        commands.mecanumRotate());

                UKF.Estimate estimate = ukf.getEstimate();
                telemetry.addData("UKF X (in)", estimate.x / IN_TO_M);
                telemetry.addData("UKF Y (in)", estimate.y / IN_TO_M);
                telemetry.addData("UKF heading (deg)", Math.toDegrees(estimate.theta));
                telemetry.addData("UKF wheel commands", commands);
                telemetry.update();
            }
        } finally {
            bot.stop();
        }
    }
}
