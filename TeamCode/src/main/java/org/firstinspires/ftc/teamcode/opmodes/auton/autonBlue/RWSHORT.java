package org.firstinspires.ftc.teamcode.opmodes.auton.autonBlue;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.lancersBotConfig;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.outtake;
import org.firstinspires.ftc.teamcode.subsystems.robot;

@Autonomous(name = "Blue auton rear wall short", group = "Autonomous")
public class RWSHORT extends LinearOpMode {
    //private turret turretSubsystem = new turret();
    //must verify constants
    private static final double blueTargetX = 86.0;
    private static final double blueTargetYBelowMidline = 61.0;
    private static final double blueTargetYAboveMidline = 83.0;

    private Follower follower;
    private DcMotor intakeMotor;
    private DcMotor pollenFlywheelMotor;
    private Servo pollenBlockerServo;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(144-56, 144-8, 90-180);
    private final Pose path1 = poseFactory.of(144-14.1342, 144-99.2856, 90-180);
    private final Pose path1Control1 = poseFactory.of(144-12.7248, 144-42.3509, 0-180);
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> pollenFlywheelMotor.setPower(1.0)),
                waitMs(2000), // let the flywheel spin up before the first release
                pollenBlockerUp(),
                waitMs(2000),
                pollenBlockerDown(),
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        //turretSubsystem.init(hardwareMap);
        intakeMotor = hardwareMap.get(DcMotor.class, lancersBotConfig.INTAKE_MOTOR);
        pollenFlywheelMotor = hardwareMap.get(DcMotor.class, lancersBotConfig.POLLEN_MOTOR);
        pollenBlockerServo = hardwareMap.get(Servo.class, lancersBotConfig.BLOCKER_SERVO_POLLEN);
        // Match the TeleOp subsystem directions so auton and TeleOp spin the same way.
        intakeMotor.setDirection(org.firstinspires.ftc.teamcode.subsystems.intake.MOTOR_DIRECTION);
        pollenFlywheelMotor.setDirection(outtake.FLYWHEEL_DIRECTION);
        intakeMotor.setPower(0);
        pollenFlywheelMotor.setPower(0);
        pollenBlockerServo.setPosition(outtake.BLOCKER_DOWN_POSITION);
        follower.setPose(start);
        follower.update();
        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            org.firstinspires.ftc.teamcode.subsystems.robot.savePoseFromPath(
                    follower.pose().x(), follower.pose().y(), follower.pose().heading());
            double robotX = follower.pose().x();
            double robotY = follower.pose().y();
            double robotHeadingDegrees = Math.toDegrees(follower.pose().heading());//chat said heading gets returned in radians but we doing posefollow degrees so will need to see this then adjust accordingly
            /*turret.AimSolution aim =
                    turretSubsystem.calculateAim(
                            robotX,
                            robotY,
                            robotHeadingDegrees,
                            blueTargetX,
                            blueTargetYBelowMidline,
                            blueTargetYAboveMidline
                    );
            turretSubsystem.update(aim.targetAngle);*/

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", robotHeadingDegrees);
            //telemetry.addData("Turret target angle", aim.targetAngle);
            //telemetry.addData("Turret current angle", turretSubsystem.getCurrentTurretDegrees());
            //telemetry.addData("Turret error", turretSubsystem.getErrorDegrees());
            //telemetry.addData("Distance to target", aim.targetDistance);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        //turretSubsystem.stop();
        intakeMotor.setPower(0);
        pollenFlywheelMotor.setPower(0);
        pollenBlockerServo.setPosition(outtake.BLOCKER_DOWN_POSITION);
        robot.savePoseFromPath(follower.pose().x(), follower.pose().y(), follower.pose().heading());
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
    private Command intakeOn() {
        return instant(() -> intakeMotor.setPower(1.0));
    }

    private Command intakeOff() {
        return instant(() -> intakeMotor.setPower(0));
    }

    private Command pollenBlockerUp() {
        return instant(() -> {
            pollenBlockerServo.setPosition(outtake.BLOCKER_UP_POSITION);
        });
    }

    private Command pollenBlockerDown() {
        return instant(() -> {
            pollenBlockerServo.setPosition(outtake.BLOCKER_DOWN_POSITION);
        });
    }
}
