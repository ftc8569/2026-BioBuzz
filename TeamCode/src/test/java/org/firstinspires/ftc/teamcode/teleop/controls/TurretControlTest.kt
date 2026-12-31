package org.firstinspires.ftc.teamcode.teleop.controls

import org.junit.Assert.*
import org.junit.Test

class TurretControlTest {
    private val turret = TurretControl(TurretCalibration(fullTravelMillis = 800))

    @Test fun calibratedTravelStopsAtNinetyDegrees() {
        val offset = 90.0 / 416.7 * 90.0 / 89.0
        assertEquals(0.5 - offset, turret.target(-90.0)!!, 1e-9)
        assertEquals(0.5, turret.target(0.0))
        assertEquals(0.5 + offset, turret.target(90.0)!!, 1e-9)
        assertNull(turret.target(-90.01))
        assertNull(turret.target(90.01))
        assertNull(turret.target(Double.NaN))
        assertNull(turret.target(null))
        assertNull(TurretControl(TurretCalibration(fullTravelMillis = -1)).target(0.0))
        val limited = TurretControl(TurretCalibration(-90.0, 90.0))
        assertNull(limited.target(91.0))
        assertEquals(turret.target(90.0), limited.target(90.0))
    }

    @Test fun `timing starts at commit and repeated positions do not delay readiness`() {
        assertFalse(turret.ready(0.5, 10))
        assertEquals(400L, turret.committed(0.5, 10))
        assertEquals(0L, turret.committed(0.5, 409))
        assertFalse(turret.ready(0.5, 409))
        assertTrue(turret.ready(0.5, 410))
        assertEquals(0.5, turret.target(0.4))
        assertFalse(turret.ready(0.75, 410))
        assertEquals(200L, turret.committed(0.75, 410))
        assertFalse(turret.ready(0.75, 609))
        assertTrue(turret.ready(0.75, 610))
        assertFalse(turret.ready(null, 610))
        turret.reset()
        assertFalse(turret.ready(0.75, 1000))
    }

    @Test fun `retarget during travel includes pending time and rear targets are rejected`() {
        turret.committed(0.0, 0)
        assertEquals(800L, turret.committed(1.0, 800))
        assertEquals(800L, turret.committed(0.75, 900))
        assertFalse(turret.ready(0.75, 1699))
        assertNull(turret.target(turret.bearing(-179.0)))
        assertEquals(-150.0, turret.bearing(-150.0), 1e-9)
        assertNull(turret.target(-208.35))
    }
}
