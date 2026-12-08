package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Random;

/**
 * SDK-independent particle filter for fusing Pinpoint motion with fixed-landmark observations.
 *
 * <p>All positions and ranges are inches; headings and bearings are degrees, counter-clockwise
 * positive. The landmark is the configured scoring-cluster center, so its field coordinates and
 * the camera mounting geometry must be calibrated before relying on the absolute estimate.
 */
public final class MonteCarloLocalizer {

    private static final int PARTICLE_COUNT = 300;
    private static final double INITIAL_POSITION_STD_IN = 3.0;
    private static final double INITIAL_HEADING_STD_DEG = 3.0;

    private static final double MOTION_NOISE_BASE_IN = 0.025;
    private static final double MOTION_NOISE_FRACTION = 0.02;
    private static final double HEADING_NOISE_BASE_DEG = 0.04;
    private static final double HEADING_NOISE_FRACTION = 0.025;

    // TODO: tune these uncertainties and particle spread using real drive/tag logs.
    private static final double BEARING_STD_DEG = 5.0;
    private static final double RANGE_STD_IN = 12.0;
    private static final double OUTLIER_LIKELIHOOD_FLOOR = 1e-4;
    private static final double RESAMPLE_ESS_FRACTION = 0.55;
    private static final double RESAMPLE_POSITION_JITTER_IN = 0.08;
    private static final double RESAMPLE_HEADING_JITTER_DEG = 0.12;
    private static final double DEGREES_TO_RADIANS = Math.PI / 180.0;

    private final double[] particleX = new double[PARTICLE_COUNT];
    private final double[] particleY = new double[PARTICLE_COUNT];
    private final double[] particleHeading = new double[PARTICLE_COUNT];
    private final double[] weights = new double[PARTICLE_COUNT];
    private final double[] logWeights = new double[PARTICLE_COUNT];
    private final double[] resampledX = new double[PARTICLE_COUNT];
    private final double[] resampledY = new double[PARTICLE_COUNT];
    private final double[] resampledHeading = new double[PARTICLE_COUNT];
    private final Random random;

    private double lastOdomX;
    private double lastOdomY;
    private double lastOdomHeadingRad;
    private Estimate estimate;
    private long acceptedObservations;
    private long rejectedObservations;

    public MonteCarloLocalizer(double startX, double startY, double startHeadingDeg) {
        this(startX, startY, startHeadingDeg, System.nanoTime());
    }

    MonteCarloLocalizer(
            double startX,
            double startY,
            double startHeadingDeg,
            long randomSeed
    ) {
        requireFinite(startX, "startX");
        requireFinite(startY, "startY");
        requireFinite(startHeadingDeg, "startHeadingDeg");
        random = new Random(randomSeed);

        double startHeadingRad = Math.toRadians(startHeadingDeg);
        for (int i = 0; i < PARTICLE_COUNT; i++) {
            particleX[i] = startX + random.nextGaussian() * INITIAL_POSITION_STD_IN;
            particleY[i] = startY + random.nextGaussian() * INITIAL_POSITION_STD_IN;
            particleHeading[i] = wrapRadians(
                    startHeadingRad
                            + random.nextGaussian() * INITIAL_HEADING_STD_DEG * DEGREES_TO_RADIANS);
            weights[i] = 1.0 / PARTICLE_COUNT;
        }

        lastOdomX = startX;
        lastOdomY = startY;
        lastOdomHeadingRad = startHeadingRad;
        estimate = calculateEstimate(false);
    }

    /**
     * Propagates particles by the latest odometry delta, then applies an optional landmark
     * observation. Pass a bearing relative to robot-forward, not camera-forward.
     */
    public Estimate update(
            double odomX,
            double odomY,
            double odomHeadingDeg,
            boolean observationValid,
            double landmarkX,
            double landmarkY,
            double measuredBearingDeg,
            double measuredRangeIn
    ) {
        requireFinite(odomX, "odomX");
        requireFinite(odomY, "odomY");
        requireFinite(odomHeadingDeg, "odomHeadingDeg");
        if (observationValid) {
            requireFinite(landmarkX, "landmarkX");
            requireFinite(landmarkY, "landmarkY");
            requireFinite(measuredBearingDeg, "measuredBearingDeg");
            requireFinite(measuredRangeIn, "measuredRangeIn");
            if (measuredRangeIn <= 0.0) {
                throw new IllegalArgumentException("measuredRangeIn must be positive");
            }
        }

        double headingRad = Math.toRadians(odomHeadingDeg);
        double fieldDeltaX = odomX - lastOdomX;
        double fieldDeltaY = odomY - lastOdomY;
        double forwardDelta = fieldDeltaX * Math.cos(lastOdomHeadingRad)
                + fieldDeltaY * Math.sin(lastOdomHeadingRad);
        double leftDelta = -fieldDeltaX * Math.sin(lastOdomHeadingRad)
                + fieldDeltaY * Math.cos(lastOdomHeadingRad);
        double headingDelta = wrapRadians(headingRad - lastOdomHeadingRad);
        propagate(forwardDelta, leftDelta, headingDelta);

        lastOdomX = odomX;
        lastOdomY = odomY;
        lastOdomHeadingRad = headingRad;

        boolean observationProcessed = false;
        if (observationValid) {
            observationProcessed = applyObservation(
                    landmarkX,
                    landmarkY,
                    measuredBearingDeg,
                    measuredRangeIn);
            if (observationProcessed) {
                acceptedObservations++;
            } else {
                rejectedObservations++;
            }
        }

        estimate = calculateEstimate(observationProcessed);
        return estimate;
    }

    public Estimate getEstimate() {
        return estimate;
    }

    public long getAcceptedObservations() {
        return acceptedObservations;
    }

    public long getRejectedObservations() {
        return rejectedObservations;
    }

    private void propagate(double forward, double left, double headingDelta) {
        double travel = Math.hypot(forward, left);
        double translationStd = MOTION_NOISE_BASE_IN + MOTION_NOISE_FRACTION * travel;
        double headingStd = (HEADING_NOISE_BASE_DEG
                + HEADING_NOISE_FRACTION * Math.abs(Math.toDegrees(headingDelta)))
                * DEGREES_TO_RADIANS;

        for (int i = 0; i < PARTICLE_COUNT; i++) {
            double noisyForward = forward + random.nextGaussian() * translationStd;
            double noisyLeft = left + random.nextGaussian() * translationStd;
            double oldHeading = particleHeading[i];
            double headingStep = headingDelta + random.nextGaussian() * headingStd;
            double newHeading = wrapRadians(oldHeading + headingStep);
            double midpointHeading = oldHeading + 0.5 * headingStep;

            particleX[i] += noisyForward * Math.cos(midpointHeading)
                    - noisyLeft * Math.sin(midpointHeading);
            particleY[i] += noisyForward * Math.sin(midpointHeading)
                    + noisyLeft * Math.cos(midpointHeading);
            particleHeading[i] = wrapRadians(newHeading);
        }
    }

    private boolean applyObservation(
            double landmarkX,
            double landmarkY,
            double measuredBearingDeg,
            double measuredRangeIn
    ) {
        double maxLogWeight = Double.NEGATIVE_INFINITY;

        for (int i = 0; i < PARTICLE_COUNT; i++) {
            double dx = landmarkX - particleX[i];
            double dy = landmarkY - particleY[i];
            double predictedBearing = Math.toDegrees(Math.atan2(dy, dx))
                    - Math.toDegrees(particleHeading[i]);
            double bearingError = normalizeDegrees(measuredBearingDeg - predictedBearing);
            double rangeError = measuredRangeIn - Math.hypot(dx, dy);
            double bearingNormalized = bearingError / BEARING_STD_DEG;
            double rangeNormalized = rangeError / RANGE_STD_IN;
            double gaussianLikelihood = Math.exp(Math.max(
                    -700.0,
                    -0.5 * bearingNormalized * bearingNormalized
                            - 0.5 * rangeNormalized * rangeNormalized));

            logWeights[i] = Math.log(Math.max(weights[i], Double.MIN_VALUE))
                    + Math.log(gaussianLikelihood + OUTLIER_LIKELIHOOD_FLOOR);
            maxLogWeight = Math.max(maxLogWeight, logWeights[i]);
        }

        if (maxLogWeight == Double.NEGATIVE_INFINITY) {
            return false;
        }

        double totalWeight = 0.0;
        for (int i = 0; i < PARTICLE_COUNT; i++) {
            weights[i] = Math.exp(logWeights[i] - maxLogWeight);
            totalWeight += weights[i];
        }
        if (!isFinite(totalWeight) || totalWeight <= 0.0) {
            setUniformWeights();
            return false;
        }

        double squaredWeightSum = 0.0;
        for (int i = 0; i < PARTICLE_COUNT; i++) {
            weights[i] /= totalWeight;
            squaredWeightSum += weights[i] * weights[i];
        }
        double effectiveSampleSize = 1.0 / squaredWeightSum;
        if (effectiveSampleSize < RESAMPLE_ESS_FRACTION * PARTICLE_COUNT) {
            resample();
        }
        return true;
    }

    private void resample() {
        double step = 1.0 / PARTICLE_COUNT;
        double position = random.nextDouble() * step;
        double cumulativeWeight = weights[0];
        int sourceIndex = 0;

        for (int i = 0; i < PARTICLE_COUNT; i++) {
            double threshold = position + i * step;
            while (threshold > cumulativeWeight && sourceIndex < PARTICLE_COUNT - 1) {
                sourceIndex++;
                cumulativeWeight += weights[sourceIndex];
            }
            resampledX[i] = particleX[sourceIndex]
                    + random.nextGaussian() * RESAMPLE_POSITION_JITTER_IN;
            resampledY[i] = particleY[sourceIndex]
                    + random.nextGaussian() * RESAMPLE_POSITION_JITTER_IN;
            resampledHeading[i] = wrapRadians(particleHeading[sourceIndex]
                    + random.nextGaussian() * RESAMPLE_HEADING_JITTER_DEG * DEGREES_TO_RADIANS);
        }

        System.arraycopy(resampledX, 0, particleX, 0, PARTICLE_COUNT);
        System.arraycopy(resampledY, 0, particleY, 0, PARTICLE_COUNT);
        System.arraycopy(resampledHeading, 0, particleHeading, 0, PARTICLE_COUNT);
        setUniformWeights();
    }

    private void setUniformWeights() {
        double uniformWeight = 1.0 / PARTICLE_COUNT;
        for (int i = 0; i < PARTICLE_COUNT; i++) {
            weights[i] = uniformWeight;
        }
    }

    private Estimate calculateEstimate(boolean observationWasProcessed) {
        double meanX = 0.0;
        double meanY = 0.0;
        double meanSin = 0.0;
        double meanCos = 0.0;
        double weightSum = 0.0;

        for (int i = 0; i < PARTICLE_COUNT; i++) {
            double weight = weights[i];
            meanX += weight * particleX[i];
            meanY += weight * particleY[i];
            meanSin += weight * Math.sin(particleHeading[i]);
            meanCos += weight * Math.cos(particleHeading[i]);
            weightSum += weight;
        }

        meanX /= weightSum;
        meanY /= weightSum;
        double meanHeading = Math.atan2(meanSin, meanCos);
        double varianceX = 0.0;
        double varianceY = 0.0;
        double varianceHeading = 0.0;
        for (int i = 0; i < PARTICLE_COUNT; i++) {
            double weight = weights[i] / weightSum;
            double dx = particleX[i] - meanX;
            double dy = particleY[i] - meanY;
            double dHeading = wrapRadians(particleHeading[i] - meanHeading);
            varianceX += weight * dx * dx;
            varianceY += weight * dy * dy;
            varianceHeading += weight * dHeading * dHeading;
        }
        return new Estimate(
                meanX,
                meanY,
                Math.toDegrees(meanHeading),
                Math.sqrt(varianceX),
                Math.sqrt(varianceY),
                Math.toDegrees(Math.sqrt(varianceHeading)),
                observationWasProcessed,
                acceptedObservations,
                rejectedObservations);
    }

    private static double normalizeDegrees(double angle) {
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    private static double wrapRadians(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static void requireFinite(double value, String name) {
        if (!isFinite(value)) {
            throw new IllegalArgumentException(name + " must be finite");
        }
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    public static final class Estimate {
        public final double x;
        public final double y;
        public final double headingDeg;
        public final double standardDeviationXIn;
        public final double standardDeviationYIn;
        public final double standardDeviationHeadingDeg;
        public final boolean observationProcessed;
        public final long acceptedObservations;
        public final long rejectedObservations;

        private Estimate(
                double x,
                double y,
                double headingDeg,
                double standardDeviationXIn,
                double standardDeviationYIn,
                double standardDeviationHeadingDeg,
                boolean observationProcessed,
                long acceptedObservations,
                long rejectedObservations
        ) {
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.standardDeviationXIn = standardDeviationXIn;
            this.standardDeviationYIn = standardDeviationYIn;
            this.standardDeviationHeadingDeg = standardDeviationHeadingDeg;
            this.observationProcessed = observationProcessed;
            this.acceptedObservations = acceptedObservations;
            this.rejectedObservations = rejectedObservations;
        }
    }
}
