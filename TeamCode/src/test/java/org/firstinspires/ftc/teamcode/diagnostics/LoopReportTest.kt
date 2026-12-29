package org.firstinspires.ftc.teamcode.diagnostics

import org.junit.Assert.*
import org.junit.Test

class LoopReportTest {
    @Test fun `brief report drains hidden stages before the next detailed display`() {
        var now = 0L
        val profiler = LoopProfiler { now }
        profiler.beginLoop()
        now = 20_000_000
        profiler.beginLoop()
        profiler.record(LoopStage.SHOOTER_LQR, 10_000_000)
        now = 1_000_000_000
        val brief = profiler.snapshotIfDue(includeStages = false)!!.single()
        assertEquals(LoopStage.LOOP_INTERVAL, brief.stage)
        assertEquals(20.0, brief.averageMs, 0.0)
        profiler.record(LoopStage.SHOOTER_LQR, 1_000_000)
        now += 1_000_000_000
        val detailed = profiler.snapshotIfDue()!!.single()
        assertEquals(LoopStage.SHOOTER_LQR, detailed.stage)
        assertEquals(1L, detailed.calls)
        assertEquals(1.0, detailed.p99Ms, 0.0)
    }
}
