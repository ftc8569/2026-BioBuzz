package org.firstinspires.ftc.teamcode.teleop

import dev.nextftc.core.commands.CommandManager
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.junit.Assert.assertEquals
import org.junit.Test
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*

class TeleOpFrameLifecycleTest {
    @Test fun `real loop reads then computes then commits before telemetry`() {
        var now = 0L
        val events = mutableListOf<String>()
        val r = TeleOpTestRig(nanoTime = { now }, runFrameworkLoop = true)
        doAnswer { events += "read"; null }.`when`(r.physical).update()
        doAnswer {
            if (it.getArgument<Double>(0) != 0.0) events += "write"
            null
        }.`when`(r.motors[0]).power = anyDouble()
        doAnswer { events += "telemetry"; true }.`when`(r.telemetry).update()
        r.op.gamepad1.right_stick_button = true
        try {
            r.runLoops(
                { r.op.gamepad1.left_stick_y = -.25f },
                { r.op.gamepad1.left_stick_y = -.5f; r.displayNanos += 200_000_000 }
            )
            // INIT first sees Y released, then a separate press confirms the closed blocker.
            val init = listOf("telemetry", "telemetry")
            val frame = listOf("read", "write", "telemetry")
            assertEquals(init + frame + frame, events)
            now += 1_000_000_000
            val stages = r.profiler.snapshotIfDue()!!.associateBy { it.stage }
            assertEquals(2L, stages.getValue(LoopStage.COMPUTE).calls)
            assertEquals(2L, stages.getValue(LoopStage.DRIVE_TOTAL).calls)
            assertEquals(2L, stages.getValue(LoopStage.MECHANISMS_TOTAL).calls)
        } finally { CommandManager.cancelAll() }
    }

    @Test fun `telemetry throttling never skips hardware commits or controller updates`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }, runFrameworkLoop = true)
        r.op.gamepad1.right_stick_button = true
        try {
            r.runLoops(
                { r.op.gamepad1.left_stick_y = -.25f },
                { r.op.gamepad1.left_stick_y = -.5f },
                { r.op.gamepad1.left_stick_y = -.75f }
            )
            now += 1_000_000_000
            val stages = r.profiler.snapshotIfDue()!!.associateBy { it.stage }
            for (stage in listOf(LoopStage.READ_INPUTS, LoopStage.DRIVE_TOTAL, LoopStage.MECHANISMS_TOTAL, LoopStage.WRITE_OUTPUTS)) {
                assertEquals(stage.label, 3L, stages.getValue(stage).calls)
            }
            val ordered = inOrder(r.motors[0])
            for (power in listOf(.225, .45, .675)) {
                ordered.verify(r.motors[0]).power = org.mockito.AdditionalMatchers.eq(power, 1e-9)
            }
            verify(r.telemetry, times(1)).update()
        } finally { CommandManager.cancelAll() }
    }
}
