package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.teleop.controls.TurretCalibration
import org.junit.Assert.assertEquals
import org.junit.Test

class TurretDiagnosticControlTest {
    @Test fun `jog expires until release and a held center button keeps the original reference`() {
        val calibration = TurretCalibration(360.0, 1, -90.0, 90.0)
        val controller = TurretDiagnosticControl()
        assertEquals(0.12, controller.update(100, calibration, 0, true, 1, null), 0.0)
        assertEquals(0.12, controller.update(110, calibration, 249, true, 1, null), 0.0)
        assertEquals(10.0, controller.angle(110, calibration)!!, 0.0)
        assertEquals(0.0, controller.update(110, calibration, 250, false, -1, null), 0.0)
        assertEquals(-0.16, controller.update(110, calibration, 270, false, 0, -15.0), 0.0)
        assertEquals(-0.12, controller.update(110, calibration, 290, false, -1, null), 0.0)
    }
}
