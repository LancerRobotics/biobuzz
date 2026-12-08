package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class MonteCarloLocalizerTest {

    @Test
    public void propagatesForwardMotionAtNinetyDegrees() {
        MonteCarloLocalizer localizer = new MonteCarloLocalizer(10.0, 20.0, 90.0, 42L);

        MonteCarloLocalizer.Estimate estimate = localizer.update(
                10.0, 30.0, 90.0, false, 0.0, 0.0, 0.0, 0.0);

        assertEquals(10.0, estimate.x, 0.5);
        assertEquals(30.0, estimate.y, 0.5);
        assertEquals(90.0, estimate.headingDeg, 0.5);
        assertTrue(estimate.standardDeviationXIn > 0.0);
    }

    @Test
    public void landmarkBearingAndRangeReduceOdometryDrift() {
        MonteCarloLocalizer localizer = new MonteCarloLocalizer(20.0, 30.0, 20.0, 123L);
        double landmarkX = 80.0;
        double landmarkY = 90.0;
        double trueBearingDeg = 25.0;
        double trueRangeIn = Math.hypot(landmarkX - 20.0, landmarkY - 30.0);
        double rawPositionError = Math.hypot(22.0 - 20.0, 34.0 - 30.0);

        MonteCarloLocalizer.Estimate estimate = null;
        for (int i = 0; i < 30; i++) {
            estimate = localizer.update(
                    22.0,
                    34.0,
                    24.0,
                    true,
                    landmarkX,
                    landmarkY,
                    trueBearingDeg,
                    trueRangeIn);
        }

        double correctedPositionError = Math.hypot(estimate.x - 20.0, estimate.y - 30.0);
        assertTrue("tag fusion should improve position error; got " + correctedPositionError,
                correctedPositionError < rawPositionError);
        assertTrue("tag fusion should improve heading error",
                Math.abs(normalizeDegrees(estimate.headingDeg - 20.0)) < 4.0);
        assertEquals(30L, estimate.acceptedObservations);
    }

    @Test
    public void headingEstimateRemainsContinuousAcrossWrap() {
        MonteCarloLocalizer localizer = new MonteCarloLocalizer(0.0, 0.0, 179.0, 7L);

        MonteCarloLocalizer.Estimate estimate = localizer.update(
                0.0, 0.0, -179.0, false, 0.0, 0.0, 0.0, 0.0);

        assertTrue(Math.abs(normalizeDegrees(estimate.headingDeg + 179.0)) < 1.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonPositiveVisionRange() {
        MonteCarloLocalizer localizer = new MonteCarloLocalizer(0.0, 0.0, 0.0, 1L);
        localizer.update(0.0, 0.0, 0.0, true, 10.0, 10.0, 45.0, 0.0);
    }

    private static double normalizeDegrees(double angle) {
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}
