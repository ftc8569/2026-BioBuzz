package org.firstinspires.ftc.teamcode.teleop

import dev.nextftc.core.commands.CommandManager
import dev.nextftc.core.components.Component
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.junit.Assert.*
import org.junit.Test
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*

class TeleOpSchedulerTest {
    @Test fun `real NextFTC lifecycle updates each control once per loop and measures all loop work`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }, runFrameworkLoop = true)
        doAnswer { now += 2_000_000; null }.`when`(r.physical).update()
        doAnswer {
            if (it.getArgument<Double>(0) != 0.0) now += 3_000_000
            null
        }.`when`(r.motors[0]).power = anyDouble()
        doAnswer { now += 5_000_000; true }.`when`(r.telemetry).update()
        r.op.addComponents(object : Component {
            override fun postUpdate() { now += 6_000_000 }
        })
        r.op.gamepad1.right_stick_button = true
        try {
            r.runLoops(
                { r.op.gamepad1.left_stick_y = -.25f },
                { r.op.gamepad1.left_stick_y = -.5f; r.displayNanos += 100_000_000 },
                { r.op.gamepad1.left_stick_y = -.75f; r.displayNanos += 100_000_000 }
            )
            now += 1_000_000_000
            val samples = r.profiler.snapshotIfDue()!!.associateBy { it.stage }
            val total = samples.getValue(LoopStage.LOOP_WORK)
            assertEquals(3L, total.calls)
            // 2 ms input + 3 ms output + 5 ms telemetry + 6 ms post-update work.
            assertEquals(16.0, total.averageMs, 0.0)
            assertEquals(16.0, total.maxMs, 0.0)
            assertEquals(3L, samples.getValue(LoopStage.DRIVE_TOTAL).calls)
            assertEquals(3L, samples.getValue(LoopStage.MECHANISMS_TOTAL).calls)
        } finally { CommandManager.cancelAll() }
    }

    @Test fun `delegated shutdown still cancels persistent commands without another update`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }, runFrameworkLoop = true)
        try {
            r.runLoops({}, {}, {})
            assertFalse(CommandManager.hasCommands())
            now += 1_000_000_000
            val samples = r.profiler.snapshotIfDue()!!.associateBy { it.stage }
            assertEquals(3L, samples.getValue(LoopStage.DRIVE_TOTAL).calls)
            assertEquals(3L, samples.getValue(LoopStage.MECHANISMS_TOTAL).calls)
        } finally { CommandManager.cancelAll() }
    }
}
