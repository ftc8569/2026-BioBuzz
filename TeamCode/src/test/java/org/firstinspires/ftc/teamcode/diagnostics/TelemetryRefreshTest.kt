package org.firstinspires.ftc.teamcode.diagnostics

import org.junit.Assert.*
import org.junit.Test

class TelemetryRefreshTest {
    @Test fun `100 control ticks publish 20 complete telemetry frames without blocking`() {
        var now = 0L
        val refresh = TelemetryRefresh { now }
        var frames = 0
        repeat(100) {
            if (refresh.isDue()) frames++
            now += 10_000_000L
        }
        assertEquals(20, frames)
    }

    @Test fun `detailed plotting and telemetry never share a frame and skip missed slots`() {
        var now = 0L
        val refresh = TelemetryRefresh { now }.apply { periodNanos = TelemetryRefresh.TELEOP_DETAIL_NANOS }
        val display = mutableListOf<Int>()
        val field = mutableListOf<Int>()
        repeat(100) {
            if (refresh.isDue()) display.add(it)
            if (refresh.fieldDue()) field.add(it)
            now += 10_000_000L
        }
        assertEquals((0 until 100 step 10).toList(), display)
        assertEquals((5 until 100 step 20).toList(), field)
        now += 500_000_000L
        assertTrue(refresh.isDue())
        assertFalse(refresh.fieldDue())
    }

    @Test fun `slow loops do not queue stale frames and reset publishes immediately`() {
        var now = 0L
        val refresh = TelemetryRefresh { now }
        assertTrue(refresh.isDue())
        now = 49_999_999L
        assertFalse(refresh.isDue())
        now = 50_000_000L
        assertTrue(refresh.isDue())
        now = 1_000_000_000L
        assertTrue(refresh.isDue())
        assertFalse(refresh.isDue())
        refresh.reset()
        assertTrue(refresh.isDue())
    }
}
