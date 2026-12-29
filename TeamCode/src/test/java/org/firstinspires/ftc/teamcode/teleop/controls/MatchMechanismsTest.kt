package org.firstinspires.ftc.teamcode.teleop.controls

import org.firstinspires.ftc.teamcode.hardware.PollenBeam
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.Vec3
import org.junit.Assert.*
import org.junit.Test
import kotlin.math.PI
import kotlin.math.tan

class MatchMechanismsTest {
    @Test fun fourthBeamChatterDoesNotCountAsFull() {
        val fourth = PollenBeam(100)
        fourth.update(false, 0)
        fourth.update(false, 100)
        fourth.update(true, 101)
        fourth.update(false, 160)
        assertEquals(false, fourth.occupied)
        fourth.update(true, 200)
        fourth.update(true, 299)
        assertEquals(false, fourth.occupied)
        fourth.update(true, 300)
        assertEquals(true, fourth.occupied)
        fourth.update(null, 301)
        assertNull(fourth.occupied)
    }

    @Test fun turretStaysStillWithoutCenterAndRejectsUnreachableTarget() {
        val turret = TurretControl()
        val calibration = TurretCalibration(360.0, 1, -90.0, 90.0)
        assertEquals(0.0, turret.track(100, 30.0, calibration), 0.0)
        turret.center(100)
        assertTrue(turret.track(100, 30.0, calibration) > 0.0)
        assertEquals(0.0, turret.track(190, 120.0, calibration), 0.0)
        assertFalse(turret.ready)
        assertEquals(0.0, turret.track(130, 30.0, calibration), 0.0)
        assertTrue(turret.ready)
    }

    @Test fun manualTurretJogRequiresReferenceAndRespectsLimits() {
        val turret = TurretControl()
        val calibration = TurretCalibration(360.0, 1, -90.0, 90.0)
        assertEquals(0.0, turret.jog(100, 1, calibration), 0.0)
        turret.center(100)
        assertEquals(0.0, turret.jog(190, 1, calibration), 0.0)
        assertTrue(turret.jog(190, -1, calibration) < 0.0)
    }

    @Test fun feedGateDropsImmediatelyAndRequiresFreshReadinessDwell() {
        val gate = MatchFireGate()
        assertFalse(gate.update(true, 0))
        assertTrue(gate.update(true, 100))
        assertFalse(gate.update(false, 101))
        assertFalse(gate.update(true, 102))
        assertFalse(gate.update(true, 201))
        assertTrue(gate.update(true, 202))
    }

    @Test fun stationaryEncoderFaultStopsTurretUntilRecentering() {
        var nowMs = 0L
        val turret = TurretControl { nowMs }
        val calibration = TurretCalibration(360.0, 1, -90.0, 90.0)
        turret.center(0)
        assertTrue(turret.track(0, 30.0, calibration) > 0.0)
        nowMs = 500
        assertEquals(0.0, turret.track(0, 30.0, calibration), 0.0)
        assertTrue(turret.faulted)
        assertEquals(0.0, turret.track(0, -30.0, calibration), 0.0)
        turret.center(0)
        assertTrue(turret.track(0, 30.0, calibration) > 0.0)
    }

    private val origin = RobotPose(0.0, 0.0, 0.0)
    private val turretAtCenter = LauncherGeometry(0.0, 0.0, 0.0)

    @Test fun sidewaysInterceptCancelsRobotVelocityAtReleaseAndInFlight() {
        val shot = solveMovingShot(Vec3(10.0, 0.0, 0.0), origin, 0.0, 2.0, 0.0,
            turretAtCenter, 0.2, 10.0)!!
        // The field displacement must cover all 10 m in X and undo the 0.4 m
        // sideways release movement plus the inherited sideways velocity.
        val angle = Math.toRadians(shot.turretDegrees)
        assertEquals(10.0, 10.0 * kotlin.math.cos(angle) * shot.flightSeconds!!, 1e-9)
        assertEquals(0.0, 0.4 + (2.0 + 10.0 * kotlin.math.sin(angle)) * shot.flightSeconds, 1e-9)
    }

    @Test fun rotationPredictsOffsetPivotPositionVelocityAndHeadingAtRelease() {
        val shot = solveMovingShot(Vec3(0.0, 5.0, 0.0), origin, 0.0, 0.0, PI / 2,
            LauncherGeometry(1.0, 0.0, 0.0), 1.0, 10.0)!!
        // At release the pivot is at (0,1) moving left at pi/2 m/s.
        assertEquals(PI / 2 / kotlin.math.sqrt(100.0 - PI * PI / 4), -tan(Math.toRadians(shot.turretDegrees)), 1e-9)
        assertEquals(4.0 / kotlin.math.sqrt(100.0 - PI * PI / 4), shot.flightSeconds!!, 1e-9)
    }

    @Test fun speedTowardTargetShortensFlightAndExcessRecedingSpeedHasNoIntercept() {
        val target = Vec3(10.0, 0.0, 0.0)
        val shot = solveMovingShot(target, origin, 2.0, 0.0, 0.0, turretAtCenter, 0.5, 10.0)!!
        assertEquals(0.75, shot.flightSeconds!!, 1e-9)
        assertEquals(7.5, shot.launchRelativeDistanceMeters, 1e-9)
        assertNull(solveMovingShot(target, origin, -11.0, 0.0, 0.0, turretAtCenter, 0.0, 10.0))
    }

    @Test fun stationaryFallbackCanAimBeforeFlightCalibration() {
        val shot = solveMovingShot(Vec3(0.0, 5.0, 0.0), origin, 0.0, 0.0, 0.0,
            turretAtCenter, 0.0, null)!!
        assertEquals(90.0, shot.turretDegrees, 1e-9)
        assertNull(shot.flightSeconds)
        assertNull(solveMovingShot(Vec3(0.0, 0.0, 0.0), origin, 0.0, 0.0, 0.0, turretAtCenter, 0.0, 10.0))
    }
}
