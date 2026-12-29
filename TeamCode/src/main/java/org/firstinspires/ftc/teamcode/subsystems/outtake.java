package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;

/**
 * Single-turret shooter with one flywheel, one hood, and a feeder wheel.
 *
 * Turret: aims with odometry (field pose -> bearing to goal -> turret angle), plus an optional
 * vision correction from {@link visionOld}. Angles are degrees, CCW positive, 0 = straight ahead.
 * The controller tracks the changing aim angle using encoder velocity and selects the nearest
 * equivalent target inside the turret's soft limits.
 *
 * Flywheel: closed-loop velocity control using the motor's encoder and velocity PIDF
 * (RUN_USING_ENCODER + setVelocity, in encoder ticks/second). The target velocity comes from
 * an interpolated distance table.
 *
 * The feeder runs only after the turret is aimed and the flywheel reaches target velocity.
 */
public class outtake {

    private enum ShotState {
        IDLE,
        WAITING_FOR_READY,
        FEEDING
    }

    private enum FlywheelSpeed {
        OFF,
        LOW,
        MEDIUM,
        HIGH
    }

    // TODO: measure the turret pivot relative to the Pinpoint origin and update these offsets.
    private static final double TURRET_PIVOT_FORWARD_IN = 0.0;
    private static final double TURRET_PIVOT_LEFT_IN = 0.0;
    private static final double TURRET_TRIM_STEP_DEG = 1.0;
    // TODO: retune encoder PIDF for each installed flywheel and battery voltage.
    public static final double FLYWHEEL_P = 59.6;
    public static final double FLYWHEEL_F = 19.8;
    private static final double HOOD_MIN_POSITION = 0.0;
    private static final double HOOD_MAX_POSITION = 1.0;
    private static final double HOOD_DEFAULT_POSITION = 0.5;
    private static final double HOOD_ADJUST_STEP = 0.02;
    // TODO: tune feeder timing and readiness timeout with the actual game pieces/robot.
    private static final double SHOOT_READY_TIMEOUT_S = 1.5;
    private static final double FEED_TIME_S = 0.8;
    // TODO: tune feeder power and direction with the installed wheel and game pieces.
    public static final double FEEDER_POWER = 0.8;

    // Shared with the autons and tuner so every OpMode spins the flywheels the same way.
    public static final DcMotorSimple.Direction FLYWHEEL_DIRECTION =
            DcMotorSimple.Direction.REVERSE;
    // TODO: verify feeder direction so it pushes pieces toward the flywheel.
    public static final DcMotorSimple.Direction FEEDER_DIRECTION =
            DcMotorSimple.Direction.FORWARD;

    // ------------------------------------------------------------------------------------
    // Field geometry
    // ------------------------------------------------------------------------------------
    private static final double FIELD_MIDLINE_Y = 72.0;

    // ------------------------------------------------------------------------------------
    // Turret calibration. From last year's robot; these MUST be verified on the current robot.
    // The encoder is reset at the physical zero position during init.
    // ------------------------------------------------------------------------------------
    // TODO: calibrate against the installed turret gear ratio and measured rotation.
    private static final double TICKS_PER_DEGREE = 4.6733;

    // Cable-safe target interval: [-45, 315) degrees.
    private static final double WRAP_CENTER = 0.0;

    // Soft limits: never drive further out than this, even if commanded.
    private static final double SOFT_LIMIT_MIN_DEG = -55.0;
    private static final double SOFT_LIMIT_MAX_DEG = 325.0;

    // Turret control. Conservative on purpose; tune on the robot.
    // kP 0.008 roughly reproduces last year's stepped power profile.
    // TODO: tune these under load and verify soft limits/target-rate filtering on the robot.
    private static final double MAX_POWER = 0.35;
    private static final double MIN_POWER = 0.07;
    private static final double KP = 0.008;        // power per degree of position error
    private static final double KD = 0.001;        // power per (deg/s) of velocity error
    private static final double MAX_TARGET_RATE_DEG_PER_SEC = 180.0;
    private static final double TARGET_RATE_FILTER_ALPHA = 0.35;
    private static final double TARGET_RATE_DEADBAND_DEG = 0.1;
    private static final double DEADBAND_DEGREES = 2.0;
    // Manual mode ignores stick values smaller than this, so stick drift doesn't move the turret.
    private static final double MANUAL_TURRET_DEADBAND = 0.1;
    // TODO: set this threshold from moving-target tests before allowing shots at speed.
    private static final double AIM_RATE_ERROR_TOLERANCE_DEG_PER_SEC = 25.0;

    // "Aimed" for the purposes of firing (slightly looser than the deadband).
    private static final double AIM_READY_TOLERANCE_DEG = 3.0;
    // TODO: calibrate projectile exit speed, release height, and flight time to add chassis-velocity
    // ballistic lead; turret tracking alone cannot cancel the robot's inherited launch velocity.

    // ------------------------------------------------------------------------------------
    // Flywheel
    // ------------------------------------------------------------------------------------
    // Distance in inches -> flywheel velocity in encoder ticks/second.
    // TODO: replace these placeholders with measured shot values. 1080/1260 are the velocities
    // from outtakeTuner, NOT measured shots. Shoot from several distances, record the velocity
    // that scores, and fill in this table.
    private static final double[] DISTANCES = {24.0, 36.0, 48.0, 60.0, 72.0};
    private static final double[] FLYWHEEL_VELOCITIES = {1080, 1080, 1170, 1260, 1260};

    // "At speed" = within the larger of these of the target velocity.
    private static final double FLYWHEEL_TOLERANCE_MIN_TPS = 40.0;
    private static final double FLYWHEEL_TOLERANCE_FRACTION = 0.04;

    // LOW / MEDIUM as fractions of the HIGH (max achievable) velocity.
    private static final double FLYWHEEL_LOW_FRACTION = 0.33;
    private static final double FLYWHEEL_MEDIUM_FRACTION = 0.66;

    // ------------------------------------------------------------------------------------
    // Configuration / hardware
    // ------------------------------------------------------------------------------------
    private DcMotorEx turretMotor;
    private DcMotorEx flywheelMotor;
    // HIGH speed: the fastest velocity (ticks/s) the closed loop can actually hold, from the
    // motor type selected in the Driver Station configuration. Set in init().
    private double flywheelMaxTicksPerSecond = 0.0;
    private DcMotor feederMotor;
    private Servo hoodServo;
    private double hoodPosition = HOOD_DEFAULT_POSITION;

    // ------------------------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------------------------
    private double turretZeroOffset = 0.0;
    private boolean turret_on = true;
    // Manual mode: the driver's stick drives the turret directly and auto-aim is ignored.
    private boolean turretManual = false;
    private double manualTurretInput = 0.0;
    private double desiredTurretDegrees = 0.0;
    private double desiredTurretRateDegPerSec = 0.0;
    private double errorDegrees = 0.0;
    private double lastDesiredTurretDegrees = 0.0;
    private long lastUpdateNanos = 0L;
    private boolean hasPreviousTurretTarget = false;
    private boolean aboveMidline;

    private FlywheelSpeed flywheelSpeed = FlywheelSpeed.HIGH;
    private double targetFlywheelVelocity = 0.0;
    private ShotState shotState = ShotState.IDLE;
    private long shotStateStartedNanos;
    private String shotStatus = "IDLE";

    /** Maps and initializes the turret, single flywheel, feeder wheel, and hood servo. */
    public void init(HardwareMap hardwareMap) {
        // Turret
        turretMotor = hardwareMap.get(
                DcMotorEx.class, lancersBotConfig.TURRET_ROTATION_MOTOR);
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD); // +power = +degrees
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // TODO: add an absolute encoder or homing switch; until then align the turret to zero
        // before INIT because this encoder reset cannot identify the physical turret angle.
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setPower(0.0);

        flywheelMotor = initFlywheel(
                hardwareMap, lancersBotConfig.FLYWHEEL_MOTOR, FLYWHEEL_P, FLYWHEEL_F);
        // Only correct if the flywheel's motor type is set right in the robot configuration.
        flywheelMaxTicksPerSecond =
                flywheelMotor.getMotorType().getAchieveableMaxTicksPerSecond();
        feederMotor = hardwareMap.get(DcMotor.class, lancersBotConfig.FEEDER_MOTOR);
        feederMotor.setDirection(FEEDER_DIRECTION);
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feederMotor.setPower(0.0);

        hoodServo = hardwareMap.get(Servo.class, lancersBotConfig.HOOD_SERVO);
        // TODO: tune hood default and servo endpoints with the installed hood.
        setHoodPosition(HOOD_DEFAULT_POSITION);
    }

    private DcMotorEx initFlywheel(
            HardwareMap hardwareMap, String motorName, double p, double f) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(FLYWHEEL_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0.0, 0.0, f));
        motor.setPower(0.0);
        return motor;
    }

    // ====================================================================================
    // Aiming + flywheel (call once per loop)
    // ====================================================================================

    /**
     * Computes turret aim from the robot pose and sets the single flywheel velocity.
     *
     * @param visionCorrectionDeg extra degrees from {@link visionOld#getAimCorrectionDeg()}
     *                            (0 for odometry-only aiming)
     */
    public AimSolution updateAim(
            double robotX,
            double robotY,
            double robotHeadingDeg,
            AimTarget target,
            double visionCorrectionDeg
    ) {
        if (!isValidAimInput(robotX, robotY, robotHeadingDeg, target, visionCorrectionDeg)) {
            stopForInvalidAim();
            return new AimSolution(Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        }
        AimSolution aim = calculateAim(
                robotX, robotY, robotHeadingDeg, target, visionCorrectionDeg);
        updateTurret(aim.targetAngle);
        updateFlywheel(aim.targetDistance);
        return aim;
    }

    public AimSolution calculateAim(
            double robotX,
            double robotY,
            double robotHeadingDeg,
            AimTarget target,
            double visionCorrectionDeg
    ) {
        if (!isValidAimInput(robotX, robotY, robotHeadingDeg, target, visionCorrectionDeg)) {
            throw new IllegalArgumentException("Aim inputs and target coordinates must be finite");
        }

        // Aim from the turret's actual pivot, not the robot center.
        double headingRad = Math.toRadians(robotHeadingDeg);
        double pivotX = robotX
                + TURRET_PIVOT_FORWARD_IN * Math.cos(headingRad)
                - TURRET_PIVOT_LEFT_IN * Math.sin(headingRad);
        double pivotY = robotY
                + TURRET_PIVOT_FORWARD_IN * Math.sin(headingRad)
                + TURRET_PIVOT_LEFT_IN * Math.cos(headingRad);

        updateFieldSide(robotY);
        double targetY = aboveMidline ? target.yAboveMidline : target.yBelowMidline;

        double dx = target.x - pivotX;
        double dy = targetY - pivotY;

        double distance = Math.hypot(dx, dy);
        double fieldBearing = Math.toDegrees(Math.atan2(dy, dx));

        // Field-relative bearing -> robot-relative angle, then apply trim + vision correction.
        double relativeAngle =
                fieldBearing - robotHeadingDeg - turretZeroOffset + visionCorrectionDeg;

        return new AimSolution(
                target.x,
                targetY,
                distance,
                relativeAngle
        );
    }

    static boolean isValidAimInput(
            double robotX,
            double robotY,
            double robotHeadingDeg,
            AimTarget target,
            double visionCorrectionDeg
    ) {
        return isFinite(robotX)
                && isFinite(robotY)
                && isFinite(robotHeadingDeg)
                && isFinite(visionCorrectionDeg)
                && target != null
                && isFinite(target.x)
                && isFinite(target.yBelowMidline)
                && isFinite(target.yAboveMidline);
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    private void stopForInvalidAim() {
        stopTurret();
        if (flywheelMotor != null) {
            flywheelMotor.setPower(0.0);
        }
        stopFeeder();
        targetFlywheelVelocity = 0.0;
        errorDegrees = Double.POSITIVE_INFINITY;
        desiredTurretRateDegPerSec = 0.0;
        lastUpdateNanos = 0L;
        hasPreviousTurretTarget = false;
        shotState = ShotState.IDLE;
        shotStatus = "ABORTED: INVALID AIM INPUT";
    }

    /** Initialize the field side from the TeleOp starting pose before the first loop. */
    public void initializeFieldSide(double robotY) {
        aboveMidline = robotY > FIELD_MIDLINE_Y;
    }

    private void updateFieldSide(double robotY) {
        // Exactly on the field midline is treated as below; this is re-evaluated every aim loop.
        aboveMidline = robotY > FIELD_MIDLINE_Y;
    }

    public boolean isAboveMidline() {
        return aboveMidline;
    }

    private static double wrapRelativeTo(double angle, double center) {
        double diff = angle - center;
        return center + ((diff + 45.0) % 360.0 + 360.0) % 360.0 - 45.0;
    }

    private void updateTurret(double requestedAngle) {
        double currentDegrees = getCurrentTurretDegrees();
        desiredTurretDegrees = selectTurretTarget(requestedAngle, currentDegrees);

        // Linear error on purpose: wrapping the error would send the turret through the cables.
        errorDegrees = desiredTurretDegrees - currentDegrees;

        if (!turret_on) {
            // Turret disabled: no power, and forget the rate history so re-enabling starts clean.
            // errorDegrees is still updated, so isTurretAimed() is true only if the driver
            // points the robot so the parked turret actually faces the goal.
            stopTurret();
            desiredTurretRateDegPerSec = 0.0;
            lastUpdateNanos = 0L;
            hasPreviousTurretTarget = false;
            return;
        }

        if (turretManual) {
            // Stick right (+) turns the turret right (clockwise), which is -degrees here.
            double stick = Math.abs(manualTurretInput) < MANUAL_TURRET_DEADBAND
                    ? 0.0
                    : manualTurretInput;
            double manualPower = -stick * MAX_POWER;
            turretMotor.setPower(applyTurretSoftLimits(manualPower, currentDegrees));
            // Forget auto-aim rate history so switching back to auto starts clean.
            desiredTurretRateDegPerSec = 0.0;
            lastUpdateNanos = 0L;
            hasPreviousTurretTarget = false;
            return;
        }

        long now = System.nanoTime();
        double dt = (lastUpdateNanos == 0L) ? 0.0 : (now - lastUpdateNanos) / 1e9;
        if (hasPreviousTurretTarget && dt > 1e-3 && dt <= 0.25) {
            // Pose-driven aim changes include chassis translation and rotation. Feed forward
            // that target angular rate while damping against the encoder-measured turret rate.
            double targetDelta = desiredTurretDegrees - lastDesiredTurretDegrees;
            double measuredTargetRate = Math.abs(targetDelta) < TARGET_RATE_DEADBAND_DEG
                    ? 0.0
                    : targetDelta / dt;
            measuredTargetRate = Math.max(
                    -MAX_TARGET_RATE_DEG_PER_SEC,
                    Math.min(MAX_TARGET_RATE_DEG_PER_SEC, measuredTargetRate));
            desiredTurretRateDegPerSec += TARGET_RATE_FILTER_ALPHA
                    * (measuredTargetRate - desiredTurretRateDegPerSec);
        } else {
            desiredTurretRateDegPerSec = 0.0;
        }
        lastUpdateNanos = now;
        lastDesiredTurretDegrees = desiredTurretDegrees;
        hasPreviousTurretTarget = true;

        double measuredRateDegPerSec = turretMotor.getVelocity() / TICKS_PER_DEGREE;
        double velocityError = desiredTurretRateDegPerSec - measuredRateDegPerSec;
        double power = KD * velocityError;
        if (Math.abs(errorDegrees) > DEADBAND_DEGREES) {
            power += KP * errorDegrees;
            if (Math.abs(power) < MIN_POWER && Math.signum(power) == Math.signum(errorDegrees)) {
                power = Math.copySign(MIN_POWER, errorDegrees);
            }
        } else if (Math.abs(desiredTurretRateDegPerSec) > 10.0
                && Math.signum(power) == Math.signum(desiredTurretRateDegPerSec)
                && Math.abs(power) < MIN_POWER) {
            power = Math.copySign(MIN_POWER, desiredTurretRateDegPerSec);
        }
        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));

        turretMotor.setPower(applyTurretSoftLimits(power, currentDegrees));
    }

    /** Hard safety: never push further past the soft limits (inward is still allowed). */
    private static double applyTurretSoftLimits(double power, double currentDegrees) {
        if (currentDegrees > SOFT_LIMIT_MAX_DEG && power > 0) {
            return 0.0;
        }
        if (currentDegrees < SOFT_LIMIT_MIN_DEG && power < 0) {
            return 0.0;
        }
        return power;
    }

    static double selectTurretTarget(double requestedAngle, double currentDegrees) {
        double wrapped = wrapRelativeTo(requestedAngle, WRAP_CENTER);
        double best = Double.NaN;
        double bestTravel = Double.POSITIVE_INFINITY;
        for (int turns = -2; turns <= 2; turns++) {
            double candidate = wrapped + 360.0 * turns;
            if (candidate < SOFT_LIMIT_MIN_DEG || candidate > SOFT_LIMIT_MAX_DEG) {
                continue;
            }
            double travel = Math.abs(candidate - currentDegrees);
            if (travel < bestTravel) {
                best = candidate;
                bestTravel = travel;
            }
        }
        if (Double.isNaN(best)) {
            return Math.max(SOFT_LIMIT_MIN_DEG,
                    Math.min(SOFT_LIMIT_MAX_DEG, wrapped));
        }
        return best;
    }

    private void updateFlywheel(double distance) {
        if (flywheelMotor == null) {
            return;
        }

        // Velocities are in encoder ticks/second, the unit setVelocity() expects.
        if (flywheelSpeed == FlywheelSpeed.OFF){
            targetFlywheelVelocity = 0.0;
        }else if (flywheelSpeed == FlywheelSpeed.LOW){
            targetFlywheelVelocity = FLYWHEEL_LOW_FRACTION * flywheelMaxTicksPerSecond;
        }else if (flywheelSpeed == FlywheelSpeed.MEDIUM) {
            targetFlywheelVelocity = FLYWHEEL_MEDIUM_FRACTION * flywheelMaxTicksPerSecond;
        }else if (flywheelSpeed == FlywheelSpeed.HIGH){
            targetFlywheelVelocity = flywheelMaxTicksPerSecond;
        }

        if (targetFlywheelVelocity != 0.0) {
            flywheelMotor.setVelocity(targetFlywheelVelocity);
        }else{
            flywheelMotor.setPower(0.0);
        }
        /*
        if (Double.isNaN(distance) || Double.isInfinite(distance) || distance < 0) {
            targetFlywheelVelocity = 0.0;
        } else {
            targetFlywheelVelocity = getFlywheelVelocityForDistance(distance);
        }

        if (flywheelMotor == null) {
            return;
        }
        if (flywheelEnabled && targetFlywheelVelocity > 0) {
            flywheelMotor.setVelocity(targetFlywheelVelocity);
        } else {
            flywheelMotor.setPower(0.0);
        }

        */
    }

    public void switchFlywheelSpeed(){ // moves between OFF, LOW, MEDIUM, HIGH in order
        if (flywheelSpeed == FlywheelSpeed.OFF){
            flywheelSpeed = FlywheelSpeed.LOW;

        } else if (flywheelSpeed == FlywheelSpeed.LOW) {
            flywheelSpeed = FlywheelSpeed.MEDIUM;

        } else if (flywheelSpeed == FlywheelSpeed.MEDIUM) {
            flywheelSpeed = FlywheelSpeed.HIGH;

        } else if (flywheelSpeed == FlywheelSpeed.HIGH){
            flywheelSpeed = FlywheelSpeed.OFF;

        }
    }

    // Required flywheel velocity (ticks/s) for a given distance, interpolated from the table.
    /* UNUSED RN
    public double getFlywheelVelocityForDistance(double distance) {
        int lastIndex = DISTANCES.length - 1;

        if (distance <= DISTANCES[0]) {
            return FLYWHEEL_VELOCITIES[0];
        }
        if (distance >= DISTANCES[lastIndex]) {
            return FLYWHEEL_VELOCITIES[lastIndex];
        }

        for (int i = 0; i < lastIndex; i++) {
            if (distance >= DISTANCES[i] && distance <= DISTANCES[i + 1]) {
                double fraction = (distance - DISTANCES[i]) / (DISTANCES[i + 1] - DISTANCES[i]);
                return FLYWHEEL_VELOCITIES[i]
                        + fraction * (FLYWHEEL_VELOCITIES[i + 1] - FLYWHEEL_VELOCITIES[i]);
            }
        }
        return 0.0;
    }

     */

    // ====================================================================================
    // Firing
    // ====================================================================================

    public void startShootSequence() {
        if (shotState != ShotState.IDLE) {
            return;
        }
        shotState = ShotState.WAITING_FOR_READY;
        shotStateStartedNanos = System.nanoTime();
        shotStatus = "WAITING FOR READY";
        stopFeeder();
    }

    public void updateShootSequence() {
        long now = System.nanoTime();
        double elapsed = (now - shotStateStartedNanos) / 1e9;

        switch (shotState) {
            case WAITING_FOR_READY:
                if (isReadyToFire()) {
                    feederMotor.setPower(FEEDER_POWER);
                    transitionShot(ShotState.FEEDING, now, "FEEDING");
                } else if (elapsed >= SHOOT_READY_TIMEOUT_S) {
                    abortShootSequence("SHOOTER NOT READY");
                }
                break;
            case FEEDING:
                if (elapsed >= FEED_TIME_S) {
                    stopFeeder();
                    transitionShot(ShotState.IDLE, now, "COMPLETE");
                }
                break;
            case IDLE:
            default:
                break;
        }
    }

    private void transitionShot(ShotState nextState, long now, String status) {
        shotState = nextState;
        shotStateStartedNanos = now;
        shotStatus = status;
    }

    private void abortShootSequence(String reason) {
        stopFeeder();
        shotState = ShotState.IDLE;
        shotStatus = "ABORTED: " + reason;
    }

    public String getShotStatus() {
        return shotStatus;
    }

    public boolean isShootSequenceActive() {
        return shotState != ShotState.IDLE;
    }

    public void setHoodPosition(double position) {
        hoodPosition = Math.max(HOOD_MIN_POSITION, Math.min(HOOD_MAX_POSITION, position));
        if (hoodServo != null) {
            hoodServo.setPosition(hoodPosition);
        }
    }

    public void adjustHood(boolean increase) {
        double delta = increase ? HOOD_ADJUST_STEP : -HOOD_ADJUST_STEP;
        setHoodPosition(hoodPosition + delta);
    }

    public void trimTurret(boolean clockwise) {
        changeTurretOffset(clockwise ? TURRET_TRIM_STEP_DEG : -TURRET_TRIM_STEP_DEG);
    }

    public double getHoodPosition() {
        return hoodPosition;
    }

    public boolean isFlywheelAtSpeed() {
        return isFlywheelAtSpeed(flywheelMotor, targetFlywheelVelocity);
    }

    private boolean isFlywheelAtSpeed(DcMotorEx motor, double targetVelocity) {
        if (flywheelSpeed == FlywheelSpeed.OFF || motor == null || targetVelocity <= 0) {
            return false;
        }
        double tolerance = Math.max(FLYWHEEL_TOLERANCE_MIN_TPS,
                FLYWHEEL_TOLERANCE_FRACTION * targetVelocity);
        return Math.abs(motor.getVelocity() - targetVelocity) <= tolerance;
    }

    public boolean isTurretAimed() {
        if (turretManual) {
            // The driver is aiming by eye, so allow firing once the turret has stopped moving.
            return Math.abs(getCurrentTurretRateDegPerSec())
                    <= AIM_RATE_ERROR_TOLERANCE_DEG_PER_SEC;
        }
        return Math.abs(errorDegrees) <= AIM_READY_TOLERANCE_DEG
                && Math.abs(desiredTurretRateDegPerSec - getCurrentTurretRateDegPerSec())
                <= AIM_RATE_ERROR_TOLERANCE_DEG_PER_SEC;
    }

    public boolean isReadyToFire() {
        return isTurretAimed() && isFlywheelAtSpeed();
    }

    // ====================================================================================
    // Turret getters / trim
    // ====================================================================================

    public double getCurrentTurretDegrees() {
        if (turretMotor == null) {
            return 0.0;
        }
        return turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
    }

    private double getCurrentTurretRateDegPerSec() {
        return turretMotor == null ? 0.0 : turretMotor.getVelocity() / TICKS_PER_DEGREE;
    }

    public double getDesiredTurretDegrees() {
        return desiredTurretDegrees;
    }

    public double getErrorDegrees() {
        return errorDegrees;
    }

    public double getDesiredTurretRateDegPerSec() {
        return desiredTurretRateDegPerSec;
    }

    public double getFlywheelVelocityNow() {
        return flywheelMotor == null ? 0.0 : flywheelMotor.getVelocity();
    }

    /*
    Adjust the calibration offset in degrees.
    Positive values are subtracted from the calculated aim angle.
     */
    public void changeTurretOffset(double amount) {
        turretZeroOffset += amount;
    }

    public void resetTurretZeroOffset(){
        turretZeroOffset = getCurrentTurretDegrees();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Robot above midline", aboveMidline);
        telemetry.addData("Turret on", turret_on);
        telemetry.addData("Turret mode", turretManual ? "MANUAL" : "AUTO");
        telemetry.addData("Shared turret target/now/err (deg)", "%.1f / %.1f / %.1f",
                desiredTurretDegrees, getCurrentTurretDegrees(), errorDegrees);
        telemetry.addData("Turret target rate (deg/s)", "%.1f", desiredTurretRateDegPerSec);
        telemetry.addData("Turret current rate (deg/s)", "%.1f", getCurrentTurretRateDegPerSec());
        telemetry.addData("Flywheel speed mode", flywheelSpeed);
        telemetry.addData("Flywheel velocity target/now (tps)", "%.0f / %.0f",
                targetFlywheelVelocity, getFlywheelVelocityNow());
        telemetry.addData("Turret aimed / flywheel ready", isTurretAimed()
                + " / " + isFlywheelAtSpeed());
        telemetry.addData("Hood position", "%.2f", hoodPosition);
        telemetry.addData("Feeder power", feederMotor == null ? 0.0 : feederMotor.getPower());
    }

    // ====================================================================================
    // Stop
    // ====================================================================================

    /** Flip the turret motor between on (aiming) and off (no power). */
    public void toggleTurret() {
        setTurretOn(!turret_on);
    }

    public void setTurretOn(boolean on) {
        turret_on = on;
        if (!on) {
            stopTurret();
        }
    }

    public boolean isTurretOn() {
        return turret_on;
    }

    /** Switch between auto-aim and manual (stick-driven) turret control. */
    public void toggleTurretManual() {
        setTurretManual(!turretManual);
    }

    public void setTurretManual(boolean manual) {
        turretManual = manual;
        manualTurretInput = 0.0;
    }

    public boolean isTurretManual() {
        return turretManual;
    }

    /** Stick value (-1..1, + = turn right). Only used in manual mode; call every loop. */
    public void setManualTurretInput(double stick) {
        manualTurretInput = Math.max(-1.0, Math.min(1.0, stick));
    }

    public void stopTurret() {
        if (turretMotor != null) {
            turretMotor.setPower(0.0);
        }
    }

    /** Stop the turret, flywheel, and feeder. */
    public void stop() {
        stopTurret();
        if (flywheelMotor != null) {
            flywheelMotor.setPower(0.0);
        }
        flywheelSpeed = FlywheelSpeed.OFF;
        stopFeeder();
    }

    private void stopFeeder() {
        if (feederMotor != null) {
            feederMotor.setPower(0.0);
        }
    }

    public static class AimSolution {
        public final double targetX;
        public final double targetY;
        public final double targetDistance;
        public final double targetAngle;

        private AimSolution(
                double targetX,
                double targetY,
                double targetDistance,
                double targetAngle
        ) {
            this.targetX = targetX;
            this.targetY = targetY;
            this.targetDistance = targetDistance;
            this.targetAngle = targetAngle;
        }

    }

    public static final class AimTarget {
        public final double x;
        public final double yBelowMidline;
        public final double yAboveMidline;

        public AimTarget(double x, double yBelowMidline, double yAboveMidline) {
            this.x = x;
            this.yBelowMidline = yBelowMidline;
            this.yAboveMidline = yAboveMidline;
        }
    }
}
