package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class OuttakeAimMathTest {

    @Test
    public void turretChoosesNearbyEquivalentAcrossCableWrap() {
        assertEquals(316.0, outtake.selectTurretTarget(-44.0, 314.0), 1e-9);
    }

    @Test
    public void turretTargetStaysInsideSoftLimits() {
        double target = outtake.selectTurretTarget(350.0, 0.0);
        assertTrue("target must be above the lower limit", target >= -55.0);
        assertTrue("target must be below the upper limit", target <= 325.0);
    }

    @Test
    public void fieldSideUsesStartingPoseAndTracksLiveOdometry() {
        outtake subsystem = new outtake();
        subsystem.initializeFieldSide(72.0);
        assertFalse("midline is treated as below", subsystem.isAboveMidline());

        outtake.AimTarget target = new outtake.AimTarget(84.0, 61.0, 83.0);
        assertEquals(61.0, subsystem.calculateAim(20.0, 71.9, 0.0, target, 0.0).targetY, 1e-9);
        assertFalse(subsystem.isAboveMidline());
        assertEquals(83.0, subsystem.calculateAim(20.0, 72.1, 0.0, target, 0.0).targetY, 1e-9);
        assertTrue(subsystem.isAboveMidline());
    }

    @Test
    public void aimInputsRejectNonFiniteOdometryAndVisionCorrection() {
        outtake.AimTarget target = new outtake.AimTarget(84.0, 61.0, 83.0);

        assertTrue(outtake.isValidAimInput(20.0, 71.9, 0.0, target, 0.0));
        assertFalse(outtake.isValidAimInput(
                Double.NaN, 71.9, 0.0, target, 0.0));
        assertFalse(outtake.isValidAimInput(
                20.0, Double.POSITIVE_INFINITY, 0.0, target, 0.0));
        assertFalse(outtake.isValidAimInput(
                20.0, 71.9, 0.0, target, Double.NaN));
        assertFalse(outtake.isValidAimInput(
                20.0, 71.9, 0.0, null, 0.0));
    }

    @Test
    public void invalidAimStopsReadinessAndReportsFailure() {
        outtake subsystem = new outtake();
        outtake.AimSolution aim = subsystem.updateAim(
                Double.NaN,
                71.9,
                0.0,
                new outtake.AimTarget(84.0, 61.0, 83.0),
                0.0);

        assertTrue(Double.isNaN(aim.targetAngle));
        assertFalse(subsystem.isTurretAimed());
        assertEquals("ABORTED: INVALID AIM INPUT", subsystem.getShotStatus());
    }
}
