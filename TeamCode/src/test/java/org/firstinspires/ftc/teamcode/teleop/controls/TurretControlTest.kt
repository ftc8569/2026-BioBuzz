package org.firstinspires.ftc.teamcode.teleop.controls

import org.junit.Assert.*
import org.junit.Test

class TurretControlTest {
    private val calibration = TurretCalibration(1440.0, 1, -90.0, 90.0)

    @Test fun `canceling the target restarts the motion watchdog before the same target returns`() {
        var now = 0L
        val turret = TurretControl { now }
        turret.center(0)
        assertEquals(0.25, turret.track(0, 40.0, calibration), 0.0)
        now = 390
        assertEquals(0.0, turret.track(0, null, calibration), 0.0)
        now = 410
        assertEquals(0.25, turret.track(0, 40.0, calibration), 0.0)
        now = 809
        assertEquals(0.25, turret.track(3, 40.0, calibration), 0.0)
        now = 1209
        assertEquals(0.0, turret.track(3, 40.0, calibration), 0.0)
        assertTrue(turret.faulted)
    }

    @Test fun `out of range arithmetic and nonfinite targets never report alignment`() {
        val turret = TurretControl()
        turret.center(Int.MIN_VALUE)
        assertEquals(0.0, turret.track(Int.MAX_VALUE, 0.0, calibration), 0.0)
        assertFalse(turret.ready)
        turret.center(0)
        assertEquals(0.0, turret.track(0, 0.0, calibration), 0.0)
        assertTrue(turret.ready)
        assertEquals(0.0, turret.track(0, Double.NaN, calibration), 0.0)
        assertFalse(turret.ready)
    }
}
