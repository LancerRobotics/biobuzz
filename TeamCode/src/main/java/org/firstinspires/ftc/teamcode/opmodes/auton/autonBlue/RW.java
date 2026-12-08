package org.firstinspires.ftc.teamcode.opmodes.auton.autonBlue;

import com.pedropathing.api.Paths;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.pedropathing.api.PoseFactory;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.outtake;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Blue Auton rear wall", group = "Autonomous")
public class RW extends LinearOpMode {
//    private turret turretSubsystem = new turret();
//must verify constants
//    private static final double blueTargetX = 86.0;
//    private static final double blueTargetYAboveMidline = 83.0;
//    private static final double blueTargetYBelowMidline = 61.0;

    private Follower follower;
    private DcMotor intakeMotor;
    private DcMotor pollenFlywheelMotor;
    private Servo pollenBlockerServo;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(144-56, 144-8, 90-180);
    private final Pose path1 = poseFactory.of(144-10.2057, 144-9.7057, 256-180);
    private final Pose path1Control1 = poseFactory.of(144-41.5224, 144-59.4542, 0-180);
    private final Pose point2 = poseFactory.of(144-56.1033, 144-122.7827, 270-180);
    private final Pose point2Control1 = poseFactory.of(144-28.7651, 144-102.2378, 0-180);
    private final Pose point3 = poseFactory.of(144-49.346, 144-129.7495, 100-180);
    private final Pose point3Control1 = poseFactory.of(144-66.9006, 144-137.3353, 0-180);
    private final Pose point4 = poseFactory.of(144-56.1423, 144-122.5448, 270-180);
    private final Pose point4Control1 = poseFactory.of(144-39.2427, 144-115.4113, 0-180);
    private final Pose point5 = poseFactory.of(144-12.729, 144-94.269, 270-180);
    private final Pose point5Control1 = poseFactory.of(144-52.73, 144-102.5819, 0-180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> pollenFlywheelMotor.setPower(1.0)),
                waitMs(2000), // let the flywheel spin up before the first release
                intakeOn(),
                pollenBlockerUp(),
                waitMs(2000),
                pollenBlockerDown(),
                follow(follower, path1()),
                follow(follower, path2()),
                pollenBlockerUp(),
                waitMs(2000),
                pollenBlockerDown(),
                follow(follower, path3()),
                pollenBlockerUp(),
                waitMs(2000),
                pollenBlockerDown(),
                follow(follower, path4()),
                pollenBlockerUp(),
                waitMs(2000),
                pollenBlockerDown(),
                intakeOff(),
                instant(() -> pollenFlywheelMotor.setPower(0)),
                follow(follower, path5())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
//        turretSubsystem.init(hardwareMap);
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
//            turret.AimSolution aim =
//                    turretSubsystem.calculateAim(
//                            robotX,
//                            robotY,
//                            robotHeadingDegrees,
//                            blueTargetX,
//                            blueTargetYBelowMidline,
//                            blueTargetYAboveMidline
//                    );
//            turretSubsystem.update(aim.targetAngle);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", robotHeadingDegrees);
//            telemetry.addData("Turret target angle", aim.targetAngle);
//            telemetry.addData("Turret current angle", turretSubsystem.getCurrentTurretDegrees());
//            telemetry.addData("Turret error", turretSubsystem.getErrorDegrees());
//            telemetry.addData("Distance to target", aim.targetDistance);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
//        turretSubsystem.stop();
        intakeMotor.setPower(0);
        pollenFlywheelMotor.setPower(0);
        pollenBlockerServo.setPosition(outtake.BLOCKER_DOWN_POSITION);
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).linear(path1, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).linear(point4, point5);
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
