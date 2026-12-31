package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.teleop.controls.TurretCalibration
import org.junit.Assert.*
import org.junit.Test

class TurretDiagnosticControlTest {
    @Test fun `one step per press with no startup move and bounded travel`() {
        val calibration = TurretCalibration(-8.0, 8.0)
        val control = TurretDiagnosticControl(calibration)
        assertNull(control.update(false, 0, null))
        assertEquals(0.5, control.update(true, 0, null))
        repeat(10) { assertEquals(calibration.position(5.0), control.update(false, 1, null)) }
        control.update(false, 0, null)
        assertEquals(calibration.position(8.0), control.update(false, 1, null))
        assertEquals(calibration.position(-8.0), control.update(false, 0, -15.0))
    }
}
