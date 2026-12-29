package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.junit.Assert.assertEquals
import org.junit.Test

class PollenSlotTelemetryTest {
    @Test fun `renders occupied empty and unknown slots in configured order`() {
        assertEquals(
            "[X] [ ] [?] [X]",
            PollenSlotTelemetry.format(listOf(true, false, null, true))
        )
    }

    @Test fun `renders all unsampled slots as unknown`() {
        assertEquals(
            "[?] [?] [?] [?]",
            PollenSlotTelemetry.format(listOf(null, null, null, null))
        )
    }

    @Test(expected = IllegalArgumentException::class)
    fun `rejects any slot count other than four`() {
        PollenSlotTelemetry.format(listOf(true, false, null))
    }
}
