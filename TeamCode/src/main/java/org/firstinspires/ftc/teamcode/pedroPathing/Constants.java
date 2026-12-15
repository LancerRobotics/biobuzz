package org.firstinspires.ftc.teamcode.pedroPathing;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;
import org.firstinspires.ftc.teamcode.subsystems.drive;
import org.firstinspires.ftc.teamcode.subsystems.robot;

public class Constants {
    // TODO: After confirming wheel directions in drive.java, run Pedro's Mecanum Tuner
    // on blocks and copy its measured directions here only through drive's shared constants.
    // Then run the forward, strafe, and turn distance tests on a measured tile/grid. Correct
    // Pinpoint direction/offset first; only after odometry is trustworthy, run the Pedro
    // forward/strafe/heading tuning procedures and enter their measured results below.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(lancersBotConfig.FRONT_LEFT_MOTOR);
        c.frontRightName.set(lancersBotConfig.FRONT_RIGHT_MOTOR);
        c.backLeftName.set(lancersBotConfig.REAR_LEFT_MOTOR);
        c.backRightName.set(lancersBotConfig.REAR_RIGHT_MOTOR);
        c.frontLeftDirection.set(drive.FRONT_LEFT_DIRECTION);
        c.frontRightDirection.set(drive.FRONT_RIGHT_DIRECTION);
        c.backLeftDirection.set(drive.REAR_LEFT_DIRECTION);
        c.backRightDirection.set(drive.REAR_RIGHT_DIRECTION);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(lancersBotConfig.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Pedro's X/Y pod fields configure the Pinpoint's forward/strafe encoder channels.
        c.xPodOffset.set(robot.PINPOINT_X_OFFSET_IN);
        c.yPodOffset.set(robot.PINPOINT_Y_OFFSET_IN);
        c.xPodDirection.set(robot.PINPOINT_X_DIRECTION);
        c.yPodDirection.set(robot.PINPOINT_Y_DIRECTION);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig =
            new ForesightConfig(c -> {
                // TODO: Tune these only after the mecanum motor signs and Pinpoint calibration
                // pass independent tests. For each axis, run the same path at low speed first,
                // record final position error and overshoot, then adjust proportional gain in
                // small increments. Tune heading separately using a measured rotation target.
                // Do not claim <5 mm accuracy until repeated start/end measurements demonstrate it.
                c.forwardTranslational.set(
                        Controller.proportional(0.3));
                c.strafeTranslational.set(
                        Controller.proportional(0.3));

                c.coast.set(
                        Controller.proportionalFeedforward(0.01));
                c.brake.set(
                        Controller.proportionalFeedforward(0.01));

                c.headingFeedback.set(
                        Controller.proportional(1.0));

                c.headingBrakeCoefficients.set(
                        Vector2D.cartesian(0.05, 0.005));

                c.linearBrakeCoefficients.set(
                        Matrix.diag(0.1, 0.1));

                c.quadraticBrakeCoefficients.set(
                        Matrix.diag(0.001, 0.001));

                // TODO: Measure forward and strafe max speed and coast-down deceleration with
                // the competition battery and robot mass, in the same units Pedro expects.
                // Repeat each measurement three times, average the stable runs, and replace
                // these placeholders. Re-run path tuning after changing these feedforward inputs.
                c.maxAchievableForwardVelocity.set(40.0);
                c.maxAchievableStrafeVelocity.set(30.0);
                c.naturalForwardDeceleration.set(40.0);
                c.naturalStrafeDeceleration.set(40.0);
            });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
