package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.outtake;
import org.firstinspires.ftc.teamcode.subsystems.robot;
import org.firstinspires.ftc.teamcode.subsystems.visionOld;
// import org.firstinspires.ftc.teamcode.subsystems.drive;

/** Small TeleOp coordinator: read controls, then delegate mechanism behavior to subsystems. */
public class lancersTeleopController {

    /*
     * GAMEPAD 1
     *   Left stick Y: forward / backward drive
     *   Left stick X: strafe
     *   Right stick X: rotate
     *   D-pad, A/B/X/Y, bumpers, triggers, Back/Start, right stick Y, and stick buttons: unused
     *
     * GAMEPAD 2
     *   Intake runs forward throughout TeleOp; X: reverse intake while held
     *   B: toggle intake ramp down / up
     *   D-pad left / right: trim turret aim
     *   D-pad up / down: adjust hood
     *   Back: reset Limelight aim correction
     *   Right bumper: feed one game piece when turret/flywheel are ready
     *   A: toggle turret auto-aim / manual
     *   Left stick X: turn the turret (manual mode only)
     *   Y, right stick, left trigger, and stick buttons: unused
     */

    private final outtake.AimTarget aimTarget;
    private final visionOld.GoalTag goalTag;
    private final double startX;
    private final double startY;
    private final double startHeading;

//    private drive robotMovement; // Controller input -> drive class
    private robot robotSubsystem;
    private visionOld camera;
    private Telemetry telemetry;
    private boolean previousShoot;
    private boolean previousTrimLeft;
    private boolean previousTrimRight;
    private boolean previousReset;
    private boolean previousHoodUp;
    private boolean previousHoodDown;
    private boolean previousBack;
    private boolean previousRampToggle;
    private boolean intakeRampFoldedDown;
    private boolean previousFlywheelTrigger;
    private boolean previousTurretManualToggle;
    private boolean initialized;

    // Set starting cordinates/heading
    public lancersTeleopController(
            outtake.AimTarget aimTarget,
            visionOld.GoalTag goalTag,
            double startX,
            double startY,
            double startHeading
    ) {
        this.aimTarget = aimTarget;
        this.goalTag = goalTag;
        this.startX = startX;
        this.startY = startY;
        this.startHeading = startHeading;
    }

    // Setting up the odopods
    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        robotSubsystem = new robot(hardwareMap, telemetry, false, false); // Creating a robot object
        robotSubsystem.setStartingPose(startX, startY, startHeading);
        robotSubsystem.initializeMonteCarloLocalization(startX, startY, startHeading);
        robotSubsystem.outtake.initializeFieldSide(startY);
        camera = new visionOld();
        camera.init(hardwareMap, goalTag);
        initialized = true;

        telemetry.addLine("Lancers TeleOp initialized");
        if (!robot.poseSaved) {
            telemetry.addLine("WARNING: no auton pose was saved - starting from default pose!");
        }
        telemetry.update();
    }

    public void start() {
        if (camera != null) {
            camera.start();
        }
        if (robotSubsystem != null) {
            robotSubsystem.intake.setIntakePower(0.8);
        }
    }
    // Gamepad input -> drive and robot system
    public void loop(Gamepad gamepad1, Gamepad gamepad2) {
        if (!initialized) {
            return;
        }

        robotSubsystem.update();
//        camera.update();
//        robotSubsystem.updateLocalization(
//               camera.hasFreshLocalizationObservation(),
//               goalTag.x,
//               goalTag.y
//               camera.getLocalizationBearingDeg(),
//               camera.getLocalizationRangeIn());
        double localizedX = robotSubsystem.getLocalizedX();
        double localizedY = robotSubsystem.getLocalizedY();
        double localizedHeading = robotSubsystem.getLocalizedHeading();
        // Use the live Pinpoint IMU heading for drive correction. MCL is currently not
        // updated in this loop, so its heading estimate can otherwise remain stale.
        double rawImuHeading = robotSubsystem.getRawHeading();
//        camera.updateAimCorrection(localizedX, localizedY, localizedHeading);

        robotSubsystem.drive.driveMecanumWithHeading(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                rawImuHeading
        );
        telemetry.addData("Drive heading hold", robotSubsystem.drive.isHeadingHoldActive());
        telemetry.addData("Drive heading error (deg)", "%.2f",
                robotSubsystem.drive.getHeadingHoldErrorDegrees());
        telemetry.addData("Drive heading correction", "%.3f",
                robotSubsystem.drive.getHeadingHoldCorrection());

        if (gamepad2.b && !previousRampToggle) {
            intakeRampFoldedDown = !intakeRampFoldedDown;
            if (intakeRampFoldedDown) {
                robotSubsystem.intake.foldDown();
            } else {
                robotSubsystem.intake.foldUp();
            }
        }
        previousRampToggle = gamepad2.b;

        // Flywheel speed control
        if (gamepad2.right_trigger_pressed && !previousFlywheelTrigger) {
            robotSubsystem.outtake.switchFlywheelSpeed();
        }
        previousFlywheelTrigger = gamepad2.right_trigger_pressed;

        if (gamepad2.dpad_left && !previousTrimLeft) {
            robotSubsystem.outtake.trimTurret(false);
        }
        if (gamepad2.dpad_right && !previousTrimRight) {
            robotSubsystem.outtake.trimTurret(true);
        }
        if (gamepad2.start && !previousReset) {  // set zeroOffset to current turret angle
            robotSubsystem.outtake.resetTurretZeroOffset();
        }
        previousTrimLeft = gamepad2.dpad_left;
        previousTrimRight = gamepad2.dpad_right;
        previousReset = gamepad2.start;

        if (gamepad2.dpad_up && !previousHoodUp) {
            robotSubsystem.outtake.adjustHood(true);
        }
        if (gamepad2.dpad_down && !previousHoodDown) {
            robotSubsystem.outtake.adjustHood(false);
        }
        previousHoodUp = gamepad2.dpad_up;
        previousHoodDown = gamepad2.dpad_down;

        // A toggles manual turret control; in manual, gamepad2 left stick X turns the turret.
        if (gamepad2.a && !previousTurretManualToggle) {
            robotSubsystem.outtake.toggleTurretManual();
        }
        previousTurretManualToggle = gamepad2.a;
        // DIRECTION MAY BE INCORRECT
        robotSubsystem.outtake.setManualTurretInput(gamepad2.left_stick_x);

        if (gamepad2.back && !previousBack) {
            camera.resetCorrection();
        }
        previousBack = gamepad2.back;

        robotSubsystem.outtake.updateAim(
                localizedX,
                localizedY,
                localizedHeading,
                aimTarget,
                camera.getAimCorrectionDeg());
        if (gamepad2.right_bumper && !previousShoot) {
            robotSubsystem.outtake.startShootSequence();
        }
        previousShoot = gamepad2.right_bumper;
        robotSubsystem.outtake.updateShootSequence();
        robotSubsystem.intake.setIntakePower(gamepad2.x ? -0.8 : 0.8);

        telemetry.addData("Intake direction", gamepad2.x ? "REVERSE" : "FORWARD");
        telemetry.addData("Shot sequence", robotSubsystem.outtake.getShotStatus());
        robotSubsystem.addTelemetry();
        camera.addTelemetry(telemetry);
        telemetry.update();
    }

    public void stop() {
        if (!initialized) {
            return;
        }
        robotSubsystem.stop();
        camera.stop();
        initialized = false;
    }
}
