package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;

import java.util.List;

/**
 * Single Limelight shared by both mechanically linked turrets.
 *
 * Aiming is odometry-first. Limelight reports individual fiducials rather than FTC SDK
 * cluster detections, so a cluster is identified by its member-tag ID range. When a member
 * of the alliance scoring cluster is visible and upright, this class compares its measured
 * bearing with the odometry-predicted bearing and filters a small correction into the aim.
 * Large disagreements and tipped clusters are rejected.
 *
 * ASSUMPTION: the Limelight is fixed to the chassis (not riding on a turret) and faces
 * forward. If it is mounted differently, change CAMERA_YAW_OFFSET_DEG (and revisit the math
 * if it sits on a turret).
 *
 * This is a plain subsystem (the old version extended OpMode, which cannot be used as a
 * subsystem). It degrades gracefully: if the Limelight is missing or unplugged the robot
 * keeps running on odometry alone.
 */
public class visionOld {

    // TODO: verify the configured Limelight pipeline index on the robot.
    private static final int APRILTAG_PIPELINE = 0;

    // ---- Tunables -----------------------------------------------------------------------
    // Camera yaw relative to robot forward, degrees, CCW positive. 0 = facing straight forward.
    // TODO: measure mounted camera yaw and position relative to the Pinpoint origin.
    private static final double CAMERA_YAW_OFFSET_DEG = 0.0;

    // Ignore results older than this (ms). Old frames + a moving robot = bad corrections.
    private static final double MAX_STALENESS_MS = 60.0;

    // Reject a reading if it disagrees with odometry by more than this. Real drift is
    // gradual, so a huge disagreement means a bad detection or a wrong tag position.
    private static final double MAX_ACCEPTED_ERROR_DEG = 20.0;

    // Low-pass filter weight for each accepted reading (0..1). Lower = smoother.
    private static final double FILTER_ALPHA = 0.25;

    // Total correction is clamped to this magnitude.
    private static final double MAX_CORRECTION_DEG = 15.0;
    private static final double MAX_SCORABLE_ROLL_DEG = 90.0;

    // TODO: replace CAD estimates with measured camera and tag heights/pitch on the final robot.
    private static final double CAMERA_HEIGHT_IN = 5.0;   // ground to camera lens
    private static final double CAMERA_PITCH_DEG = 7.5;   // camera tilt above horizontal
    private static final double TAG_HEIGHT_IN = 70.0;     // ground to tag center

    // Only a warning flag unless true. Leave false until the camera geometry above is real.
    private static final boolean GATE_ON_DISTANCE = false;
    private static final double MAX_DISTANCE_DISAGREEMENT_IN = 24.0;

    // ---- State --------------------------------------------------------------------------
    private Limelight3A limelight;
    private int firstClusterTagId = -1;
    private int lastClusterTagId = -1;
    private String expectedClusterName = "UNKNOWN";
    private double tagX = 72.0;
    private double tagY = 72.0;

    private double correctionDeg = 0.0;
    private boolean tagVisible = false;
    private boolean clusterScorable = false;
    private boolean correctionAppliedThisLoop = false;
    private boolean distanceMismatch = false;
    private double lastTx = 0.0;
    private double lastClusterRollDeg = Double.NaN;
    private int lastTagId = -1;
    private double lastErrorDeg = 0.0;
    private double lastVisionDistanceIn = Double.NaN;
    private int acceptedCount = 0;
    private int rejectedCount = 0;
    private String status = "NOT INITIALIZED";

    public void init(HardwareMap hardwareMap, GoalTag goalTag) {
        this.firstClusterTagId = goalTag.firstTagId;
        this.lastClusterTagId = goalTag.lastTagId;
        this.expectedClusterName = goalTag.clusterName;
        this.tagX = goalTag.x;
        this.tagY = goalTag.y;
        try {
            limelight = hardwareMap.get(Limelight3A.class, lancersBotConfig.LIMELIGHT);
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(APRILTAG_PIPELINE);
            status = "READY";
        } catch (IllegalArgumentException e) {
            // Odometry-only fallback.
            limelight = null;
            status = "NO LIMELIGHT (odometry only)";
        }
    }

    public void start() {
        if (limelight != null) {
            limelight.start();
        }
    }

    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    /** Poll and validate the latest scoring-tag observation once per loop. */
    public void update() {
        tagVisible = false;
        clusterScorable = false;
        correctionAppliedThisLoop = false;
        distanceMismatch = false;
        lastClusterRollDeg = Double.NaN;
        lastTagId = -1;

        if (limelight == null) {
            return;
        }

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            status = "NO RESULT";
            return;
        }
        if (result.getStaleness() > MAX_STALENESS_MS) {
            status = "STALE";
            return;
        }

        LLResultTypes.FiducialResult match = null;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags != null) {
            for (LLResultTypes.FiducialResult tag : tags) {
                int tagId = tag.getFiducialId();
                if (tagId >= firstClusterTagId && tagId <= lastClusterTagId) {
                    match = tag;
                    break;
                }
            }
        }
        if (match == null) {
            status = "CORRECT TAG NOT SEEN";
            return;
        }

        tagVisible = true;
        lastTagId = match.getFiducialId();
        lastTx = match.getTargetXDegrees();
        lastVisionDistanceIn = distanceFromTy(match.getTargetYDegrees());
        Pose3D tagPose = match.getTargetPoseCameraSpace();
        if (tagPose == null || tagPose.getOrientation() == null) {
            status = "CLUSTER POSE UNAVAILABLE";
            return;
        }
        lastClusterRollDeg = tagPose.getOrientation().getRoll(AngleUnit.DEGREES);
        clusterScorable = Math.abs(lastClusterRollDeg) < MAX_SCORABLE_ROLL_DEG;
        if (!clusterScorable) {
            correctionDeg = 0.0;
            status = "TARGET CLUSTER TIPPED";
            return;
        }

        status = "TAG OBSERVATION READY";
    }

    /**
     * Update the turret-only residual after MCL has fused this frame's tag observation.
     * This keeps the aiming correction from double-counting the localization update.
     */
    public void updateAimCorrection(double robotX, double robotY, double robotHeadingDeg) {
        correctionAppliedThisLoop = false;
        if (!hasFreshLocalizationObservation()) {
            return;
        }

        // Bearing to the tag in the robot frame (CCW positive).
        double predicted = normalize180(
                Math.toDegrees(Math.atan2(tagY - robotY, tagX - robotX)) - robotHeadingDeg);
        // Limelight tx is positive when the tag is to the RIGHT (clockwise), so negate it.
        double measured = normalize180(CAMERA_YAW_OFFSET_DEG - lastTx);

        lastErrorDeg = normalize180(measured - predicted);

        double odoDistance = Math.hypot(tagX - robotX, tagY - robotY);
        if (!Double.isNaN(lastVisionDistanceIn)
                && Math.abs(lastVisionDistanceIn - odoDistance) > MAX_DISTANCE_DISAGREEMENT_IN) {
            distanceMismatch = true;
            if (GATE_ON_DISTANCE) {
                rejectedCount++;
                status = "REJECTED (distance)";
                return;
            }
        }

        if (Math.abs(lastErrorDeg) > MAX_ACCEPTED_ERROR_DEG) {
            rejectedCount++;
            status = "REJECTED (bearing)";
            return;
        }

        correctionDeg += FILTER_ALPHA * (lastErrorDeg - correctionDeg);
        correctionDeg = Math.max(-MAX_CORRECTION_DEG, Math.min(MAX_CORRECTION_DEG, correctionDeg));
        correctionAppliedThisLoop = true;
        acceptedCount++;
        status = "TRACKING";
    }

    /** Degrees to ADD to each turret's odometry-based aim angle. */
    public double getAimCorrectionDeg() {
        return correctionDeg;
    }

    /** True only for a fresh, upright scoring-tag detection in the current camera update. */
    public boolean hasFreshLocalizationObservation() {
        return tagVisible && clusterScorable
                && isFinite(lastVisionDistanceIn) && lastVisionDistanceIn > 0.0;
    }

    /** Scoring-tag bearing relative to robot-forward, CCW positive. */
    public double getLocalizationBearingDeg() {
        return normalize180(CAMERA_YAW_OFFSET_DEG - lastTx);
    }

    /** Horizontal camera-to-tag range in inches estimated from calibrated camera geometry. */
    public double getLocalizationRangeIn() {
        return lastVisionDistanceIn;
    }

    /** Clear the held correction (e.g. after relocalizing or a heading reset). */
    public void resetCorrection() {
        correctionDeg = 0.0;
    }

    public boolean isTagVisible() {
        return tagVisible;
    }

    /** True when a member of the alliance scoring cluster is visible and upright. */
    public boolean isClusterScorable() {
        return clusterScorable;
    }

    public double getVisionDistanceIn() {
        return lastVisionDistanceIn;
    }

    public String getStatus() {
        return status;
    }

    public void addTelemetry(org.firstinspires.ftc.robotcore.external.Telemetry telemetry) {
        telemetry.addData("Vision status", status);
        telemetry.addData("Vision cluster", expectedClusterName);
        telemetry.addData("Vision cluster member ID", lastTagId);
        telemetry.addData("Vision cluster visible / scorable", tagVisible + " / " + clusterScorable);
        telemetry.addData("Vision cluster roll (deg)", "%.1f", lastClusterRollDeg);
        telemetry.addData("Vision tx (deg)", "%.2f", lastTx);
        telemetry.addData("Vision odo-vs-camera error (deg)", "%.2f", lastErrorDeg);
        telemetry.addData("Vision aim correction (deg)", "%.2f", correctionDeg);
        telemetry.addData("Vision distance (in)", "%.1f", lastVisionDistanceIn);
        telemetry.addData("MCL horizontal tag range (in)", "%.1f", getLocalizationRangeIn());
        telemetry.addData("Vision distance mismatch", distanceMismatch);
        telemetry.addData("Vision accepted / rejected", acceptedCount + " / " + rejectedCount);
    }

    // Horizontal distance to the tag from the camera, using the vertical angle.
    private double distanceFromTy(double tyDeg) {
        double angleToTarget = CAMERA_PITCH_DEG + tyDeg;
        double tan = Math.tan(Math.toRadians(angleToTarget));
        if (Math.abs(tan) < 1e-3) {
            return Double.NaN;
        }
        return (TAG_HEIGHT_IN - CAMERA_HEIGHT_IN) / tan;
    }

    private static double normalize180(double angle) {
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    public static final class GoalTag {
        public final String clusterName;
        public final int firstTagId;
        public final int lastTagId;
        public final double x;
        public final double y;

        public GoalTag(String clusterName, int firstTagId, int lastTagId, double x, double y) {
            if (clusterName == null || firstTagId < 0 || lastTagId < firstTagId) {
                throw new IllegalArgumentException("Invalid AprilTag cluster configuration");
            }
            this.clusterName = clusterName;
            this.firstTagId = firstTagId;
            this.lastTagId = lastTagId;
            this.x = x;
            this.y = y;
        }
    }
}
