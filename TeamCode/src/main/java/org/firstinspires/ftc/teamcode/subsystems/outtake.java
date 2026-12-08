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
 * Shared double-turret shooter: one central rotation motor aims both turrets together,
 * while pollen and nectar have independent flywheels, blocker servos, and hood servos.
 *
 * Turret: aims with odometry (field pose -> bearing to goal -> turret angle), plus an optional
 * vision correction from {@link vision}. Angles are degrees, CCW positive, 0 = straight ahead.
 * The controller tracks the changing aim angle using encoder velocity and selects the nearest
 * equivalent target inside the turret's soft limits.
 *
 * Flywheel: closed-loop velocity control using the motor's encoder and velocity PIDF
 * (RUN_USING_ENCODER + setVelocity, in encoder ticks/second). The target velocity comes from
 * an interpolated distance table; the two flywheels have independent PIDF settings.
 *
 * Blockers: positional servos release pollen then nectar after the shared turret and flywheels
 * are ready. The intake belt moves game pieces past the blockers.
 */
public class outtake {

    private enum ShotState {
        IDLE,
        WAITING_FOR_POLLEN,
        RELEASING_POLLEN,
        WAITING_FOR_NECTAR,
        RELEASING_NECTAR
    }

    // TODO: measure the turret pivot relative to the Pinpoint origin and update these offsets.
    private static final double TURRET_PIVOT_FORWARD_IN = 0.0;
    private static final double TURRET_PIVOT_LEFT_IN = 0.0;
    private static final double TURRET_TRIM_STEP_DEG = 1.0;
    // TODO: retune encoder PIDF for each installed flywheel and battery voltage.
    public static final double POLLEN_FLYWHEEL_P = 59.6;
    public static final double POLLEN_FLYWHEEL_F = 19.8;
    public static final double NECTAR_FLYWHEEL_P = 50.04;
    public static final double NECTAR_FLYWHEEL_F = 20.84;
    private static final double HOOD_MIN_POSITION = 0.0;
    private static final double HOOD_MAX_POSITION = 1.0;
    private static final double HOOD_DEFAULT_POSITION = 0.5;
    private static final double HOOD_ADJUST_STEP = 0.02;
    // TODO: tune blocker release timing and readiness timeout with the actual game pieces/robot.
    private static final double SHOOT_READY_TIMEOUT_S = 1.5;
    private static final double POLLEN_RELEASE_TIME_S = 0.8;
    private static final double NECTAR_RELEASE_TIME_S = 0.8;

    // TODO: adjust these servo positions to match the installed pollen/nectar blockers.
    public static final double BLOCKER_DOWN_POSITION = 0.0;
    public static final double BLOCKER_UP_POSITION = 1.0;

    // Shared with the autons and tuner so every OpMode spins the flywheels the same way.
    public static final DcMotorSimple.Direction FLYWHEEL_DIRECTION =
            DcMotorSimple.Direction.REVERSE;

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

    // ------------------------------------------------------------------------------------
    // Configuration / hardware
    // ------------------------------------------------------------------------------------
    private DcMotorEx turretMotor;
    private DcMotorEx pollenFlywheelMotor;
    private DcMotorEx nectarFlywheelMotor;
    private Servo pollenBlockerServo;
    private Servo nectarBlockerServo;
    private Servo pollenHoodServo;
    private Servo nectarHoodServo;
    private double pollenHoodPosition = HOOD_DEFAULT_POSITION;
    private double nectarHoodPosition = HOOD_DEFAULT_POSITION;

    // ------------------------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------------------------
    private double turretZeroOffset = 0.0;
    private double desiredTurretDegrees = 0.0;
    private double desiredTurretRateDegPerSec = 0.0;
    private double errorDegrees = 0.0;
    private double lastDesiredTurretDegrees = 0.0;
    private long lastUpdateNanos = 0L;
    private boolean hasPreviousTurretTarget = false;
    private boolean aboveMidline;

    private boolean flywheelsEnabled = true;
    private double targetPollenVelocity = 0.0;
    private double targetNectarVelocity = 0.0;
    private ShotState shotState = ShotState.IDLE;
    private long shotStateStartedNanos;
    private String shotStatus = "IDLE";

    /** Maps and initializes the shared turret, shooter flywheels, blockers, and hood servos. */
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

        pollenFlywheelMotor = initFlywheel(
                hardwareMap,
                lancersBotConfig.POLLEN_MOTOR,
                POLLEN_FLYWHEEL_P,
                POLLEN_FLYWHEEL_F);
        nectarFlywheelMotor = initFlywheel(
                hardwareMap,
                lancersBotConfig.NECTAR_MOTOR,
                NECTAR_FLYWHEEL_P,
                NECTAR_FLYWHEEL_F);

        pollenBlockerServo = hardwareMap.get(
                Servo.class, lancersBotConfig.BLOCKER_SERVO_POLLEN);
        nectarBlockerServo = hardwareMap.get(
                Servo.class, lancersBotConfig.BLOCKER_SERVO_NECTAR);
        setPollenBlockerDown();
        setNectarBlockerDown();

        pollenHoodServo = hardwareMap.get(
                Servo.class, lancersBotConfig.POLLEN_OUTTAKE_SERVO);
        nectarHoodServo = hardwareMap.get(
                Servo.class, lancersBotConfig.NECTAR_OUTTAKE_SERVO);
        // TODO: tune independent hood defaults and servo endpoints with the installed hoods.
        setPollenHoodPosition(HOOD_DEFAULT_POSITION);
        setNectarHoodPosition(HOOD_DEFAULT_POSITION);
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
     * Computes one shared turret aim from the robot pose and sets both flywheel velocities.
     *
     * @param visionCorrectionDeg extra degrees from {@link vision#getAimCorrectionDeg()}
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
        updateFlywheels(aim.targetDistance);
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
        if (pollenFlywheelMotor != null) {
            pollenFlywheelMotor.setPower(0.0);
        }
        if (nectarFlywheelMotor != null) {
            nectarFlywheelMotor.setPower(0.0);
        }
        if (pollenBlockerServo != null) {
            setPollenBlockerDown();
        }
        if (nectarBlockerServo != null) {
            setNectarBlockerDown();
        }
        targetPollenVelocity = 0.0;
        targetNectarVelocity = 0.0;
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

        // Hard safety: never push further past the soft limits (inward is still allowed).
        if (currentDegrees > SOFT_LIMIT_MAX_DEG && power > 0) {
            power = 0.0;
        }
        if (currentDegrees < SOFT_LIMIT_MIN_DEG && power < 0) {
            power = 0.0;
        }

        turretMotor.setPower(power);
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

    private void updateFlywheels(double distance) {
        if (Double.isNaN(distance) || Double.isInfinite(distance) || distance < 0) {
            targetPollenVelocity = 0.0;
            targetNectarVelocity = 0.0;
        } else {
            targetPollenVelocity = getFlywheelVelocityForDistance(distance);
            targetNectarVelocity = getFlywheelVelocityForDistance(distance);
        }

        if (flywheelsEnabled && targetPollenVelocity > 0) {
            pollenFlywheelMotor.setVelocity(targetPollenVelocity);
        } else {
            pollenFlywheelMotor.setPower(0.0);
        }
        if (flywheelsEnabled && targetNectarVelocity > 0) {
            nectarFlywheelMotor.setVelocity(targetNectarVelocity);
        } else {
            nectarFlywheelMotor.setPower(0.0);
        }
    }

    // Required flywheel velocity (ticks/s) for a given distance, interpolated from the table.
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

    // ====================================================================================
    // Firing
    // ====================================================================================

    public void startShootSequence() {
        if (shotState != ShotState.IDLE) {
            return;
        }
        shotState = ShotState.WAITING_FOR_POLLEN;
        shotStateStartedNanos = System.nanoTime();
        shotStatus = "WAITING FOR POLLEN";
        setPollenBlockerDown();
        setNectarBlockerDown();
    }

    public void updateShootSequence() {
        long now = System.nanoTime();
        double elapsed = (now - shotStateStartedNanos) / 1e9;

        switch (shotState) {
            case WAITING_FOR_POLLEN:
                if (isPollenReadyToFire()) {
                    setPollenBlockerUp();
                    transitionShot(ShotState.RELEASING_POLLEN, now, "RELEASING POLLEN");
                } else if (elapsed >= SHOOT_READY_TIMEOUT_S) {
                    abortShootSequence("POLLEN NOT READY");
                }
                break;
            case RELEASING_POLLEN:
                if (elapsed >= POLLEN_RELEASE_TIME_S) {
                    setPollenBlockerDown();
                    transitionShot(
                            ShotState.WAITING_FOR_NECTAR, now, "WAITING FOR NECTAR");
                }
                break;
            case WAITING_FOR_NECTAR:
                if (isNectarReadyToFire()) {
                    setNectarBlockerUp();
                    transitionShot(ShotState.RELEASING_NECTAR, now, "RELEASING NECTAR");
                } else if (elapsed >= SHOOT_READY_TIMEOUT_S) {
                    abortShootSequence("NECTAR NOT READY");
                }
                break;
            case RELEASING_NECTAR:
                if (elapsed >= NECTAR_RELEASE_TIME_S) {
                    setNectarBlockerDown();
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
        setPollenBlockerDown();
        setNectarBlockerDown();
        shotState = ShotState.IDLE;
        shotStatus = "ABORTED: " + reason;
    }

    public String getShotStatus() {
        return shotStatus;
    }

    public boolean isShootSequenceActive() {
        return shotState != ShotState.IDLE;
    }

    public void setPollenBlockerUp() {
        if (pollenBlockerServo != null) {
            pollenBlockerServo.setPosition(BLOCKER_UP_POSITION);
        }
    }

    public void setPollenBlockerDown() {
        if (pollenBlockerServo != null) {
            pollenBlockerServo.setPosition(BLOCKER_DOWN_POSITION);
        }
    }

    public void setNectarBlockerUp() {
        if (nectarBlockerServo != null) {
            nectarBlockerServo.setPosition(BLOCKER_UP_POSITION);
        }
    }

    public void setNectarBlockerDown() {
        if (nectarBlockerServo != null) {
            nectarBlockerServo.setPosition(BLOCKER_DOWN_POSITION);
        }
    }

    public void setPollenHoodPosition(double position) {
        pollenHoodPosition = Math.max(HOOD_MIN_POSITION,
                Math.min(HOOD_MAX_POSITION, position));
        if (pollenHoodServo != null) {
            pollenHoodServo.setPosition(pollenHoodPosition);
        }
    }

    public void setNectarHoodPosition(double position) {
        nectarHoodPosition = Math.max(HOOD_MIN_POSITION,
                Math.min(HOOD_MAX_POSITION, position));
        if (nectarHoodServo != null) {
            nectarHoodServo.setPosition(nectarHoodPosition);
        }
    }

    public void adjustPollenHood(double amount) {
        setPollenHoodPosition(pollenHoodPosition + amount);
    }

    public void adjustNectarHood(double amount) {
        setNectarHoodPosition(nectarHoodPosition + amount);
    }

    public void adjustBothHoods(boolean increase) {
        double delta = increase ? HOOD_ADJUST_STEP : -HOOD_ADJUST_STEP;
        adjustPollenHood(delta);
        adjustNectarHood(delta);
    }

    public void trimTurret(boolean clockwise) {
        changeTurretOffset(clockwise ? TURRET_TRIM_STEP_DEG : -TURRET_TRIM_STEP_DEG);
    }

    public double getPollenHoodPosition() {
        return pollenHoodPosition;
    }

    public double getNectarHoodPosition() {
        return nectarHoodPosition;
    }

    /** Spin the flywheel up (true) or let it coast down (false). */
    public void setFlywheelEnabled(boolean enabled) {
        flywheelsEnabled = enabled;
    }

    public boolean isPollenFlywheelAtSpeed() {
        return isFlywheelAtSpeed(pollenFlywheelMotor, targetPollenVelocity);
    }

    public boolean isNectarFlywheelAtSpeed() {
        return isFlywheelAtSpeed(nectarFlywheelMotor, targetNectarVelocity);
    }

    private boolean isFlywheelAtSpeed(DcMotorEx motor, double targetVelocity) {
        if (!flywheelsEnabled || targetVelocity <= 0) {
            return false;
        }
        double tolerance = Math.max(FLYWHEEL_TOLERANCE_MIN_TPS,
                FLYWHEEL_TOLERANCE_FRACTION * targetVelocity);
        return Math.abs(motor.getVelocity() - targetVelocity) <= tolerance;
    }

    public boolean isTurretAimed() {
        return Math.abs(errorDegrees) <= AIM_READY_TOLERANCE_DEG
                && Math.abs(desiredTurretRateDegPerSec - getCurrentTurretRateDegPerSec())
                <= AIM_RATE_ERROR_TOLERANCE_DEG_PER_SEC;
    }

    public boolean isPollenReadyToFire() {
        return isTurretAimed() && isPollenFlywheelAtSpeed();
    }

    public boolean isNectarReadyToFire() {
        return isTurretAimed() && isNectarFlywheelAtSpeed();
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

    public double getPollenFlywheelVelocityNow() {
        return pollenFlywheelMotor == null ? 0.0 : pollenFlywheelMotor.getVelocity();
    }

    public double getNectarFlywheelVelocityNow() {
        return nectarFlywheelMotor == null ? 0.0 : nectarFlywheelMotor.getVelocity();
    }

    /*
    Adjust the calibration offset in degrees.
    Positive values are subtracted from the calculated aim angle.
     */
    public void changeTurretOffset(double amount) {
        turretZeroOffset += amount;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Robot above midline", aboveMidline);
        telemetry.addData("Shared turret target/now/err (deg)", "%.1f / %.1f / %.1f",
                desiredTurretDegrees, getCurrentTurretDegrees(), errorDegrees);
        telemetry.addData("Turret target rate (deg/s)", "%.1f", desiredTurretRateDegPerSec);
        telemetry.addData("Turret current rate (deg/s)", "%.1f", getCurrentTurretRateDegPerSec());
        telemetry.addData("Pollen velocity target/now (tps)", "%.0f / %.0f",
                targetPollenVelocity, getPollenFlywheelVelocityNow());
        telemetry.addData("Nectar velocity target/now (tps)", "%.0f / %.0f",
                targetNectarVelocity, getNectarFlywheelVelocityNow());
        telemetry.addData("Turret aimed / flywheels ready", isTurretAimed() + " / "
                + isPollenFlywheelAtSpeed() + " / " + isNectarFlywheelAtSpeed());
        telemetry.addData("Pollen / nectar hood position", "%.2f / %.2f",
                pollenHoodPosition, nectarHoodPosition);
    }

    // ====================================================================================
    // Stop
    // ====================================================================================

    public void stopTurret() {
        if (turretMotor != null) {
            turretMotor.setPower(0.0);
        }
    }

    /** Stop everything (shared turret, both flywheels and both blockers). */
    public void stop() {
        stopTurret();
        if (pollenFlywheelMotor != null) {
            pollenFlywheelMotor.setPower(0.0);
        }
        if (nectarFlywheelMotor != null) {
            nectarFlywheelMotor.setPower(0.0);
        }
        if (pollenBlockerServo != null) {
            setPollenBlockerDown();
        }
        if (nectarBlockerServo != null) {
            setNectarBlockerDown();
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
