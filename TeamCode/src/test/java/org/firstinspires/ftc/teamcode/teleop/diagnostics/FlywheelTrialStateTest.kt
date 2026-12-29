package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.subsystems.FlywheelLqrConfig
import org.junit.Assert.*
import org.junit.Test

class FlywheelTrialStateTest {
    private val settings = FlywheelTrialSettings(3240.0, 0.5, FlywheelLqrConfig(0.0024, 0.00015, 10.0, 3.0), 0.008)

    @Test fun `held input cannot arm a trial across init or while the flywheel is coasting`() {
        val state = FlywheelTrialState(heldAtStart = true) { settings }
        state.update(0, true, false, true, 0.0)
        assertNull(state.capture)
        state.update(10, false, false, true, 0.0)
        state.update(20, true, false, true, 100.0)
        state.update(30, true, false, true, 0.0)
        assertNull(state.capture)
        state.update(40, false, false, true, 0.0)
        state.update(50, true, false, false, 0.0)
        state.update(60, true, false, true, 0.0)
        assertNull(state.capture)
    }

    @Test fun `capture freezes settings until stop and requires a fresh edge after export`() {
        var live = settings
        val state = FlywheelTrialState(heldAtStart = false) { live }
        assertNull(state.update(0, true, false, true, 0.0))
        live = settings.copy(targetRpm = 3600.0)
        assertNull(state.update(499_999_999, true, false, true, 3000.0))
        assertSame(settings, state.capture!!.settings)
        val reason = state.update(500_000_000, true, false, true, 3000.0)
        assertEquals(FlywheelTrialEnd.COMPLETED, reason)
        assertNotNull(state.finish(reason!!))
        state.update(510_000_000, false, false, true, 0.0)
        state.update(520_000_000, true, false, true, 0.0)
        assertNull(state.capture)
        state.exportFinished("Saved")
        state.update(530_000_000, true, false, true, 0.0)
        assertNull(state.capture)
        state.update(540_000_000, false, false, true, 0.0)
        state.update(550_000_000, true, false, true, 0.0)
        assertSame(live, state.capture!!.settings)
        assertEquals(FlywheelTrialEnd.FAILED, state.update(560_000_000, true, false, true, Double.NaN))
    }
}
