package org.firstinspires.ftc.teamcode.teleop

import com.qualcomm.robotcore.util.RobotLog
import dev.nextftc.core.commands.CommandManager
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.junit.After
import org.junit.Test
import org.mockito.ArgumentMatchers.*
import org.mockito.Mockito.*

class TelemetryToggleTest {
    @After fun cancelCommands() = CommandManager.cancelAll()

    @Test fun `right stick click hides details but keeps pollen status and timing without retoggling`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad1.right_stick_button = true
        repeat(3) { r.frame(); r.displayNanos += 200_000_000 }
        r.op.gamepad1.right_stick_button = false
        r.frame()
        verify(r.telemetry).clearAll()
        verify(r.telemetry, times(4)).addData(eq("Loop interval (ms)"), eq("%.2f"), anyDouble())
        verify(r.telemetry, times(4)).addData("Pollen slots (1=flywheel -> 4=intake)", "[?] [?] [?] [?]")
        verify(r.telemetry, times(4)).addData("Beam legend", "[X] occupied | [ ] empty | [?] unknown")
        verify(r.telemetry, times(4)).addData("Red HIVE", "Not visible | Last: unknown")
        verify(r.telemetry, times(4)).addData("Blue HIVE", "Not visible | Last: unknown")
        verify(r.telemetry, times(4)).addData(eq("Field (in, deg)"), eq("%s | %.1f / %.1f / %.1f"),
            eq("Pinpoint only"), anyDouble(), anyDouble(), anyDouble())
        verify(r.telemetry, times(4)).addData("Blocker", "Closed")
        verify(r.telemetry, times(4)).update()
        verifyNoMoreInteractions(r.telemetry)
    }

    @Test fun `asking for a chase without the ball camera says why even with details hidden`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad1.right_stick_button = true
        r.frame()
        clearInvocations(r.telemetry)
        r.op.gamepad2.a = true
        r.displayNanos += 200_000_000
        r.frame()
        verify(r.telemetry).addData("Auto dog (hold G2 A)", "OFF: no ball camera")
    }

    @Test fun `a second click restores details and clears stale encoder deltas`() {
        val r = TeleOpTestRig().apply { start() }
        r.motors.take(4).forEach { `when`(it.currentPosition).thenReturn(50) }
        r.frame()
        verify(r.telemetry).addData("Detailed logging (G1 right-stick click)", "On")
        r.op.gamepad1.right_stick_button = true
        r.frame()
        r.op.gamepad1.right_stick_button = false
        r.displayNanos += 50_000_000
        r.frame()

        r.motors.take(4).forEach { `when`(it.currentPosition).thenReturn(125) }
        clearInvocations(r.telemetry)
        r.op.gamepad1.right_stick_button = true
        r.frame()
        verify(r.telemetry).clearAll()
        verify(r.telemetry).addData("Detailed logging (G1 right-stick click)", "On")
        verify(r.telemetry).addData(eq("Shooter flywheel 1 RPM (driveFL)"), eq("%.0f"), anyDouble())
        verify(r.telemetry).addData("Drive encoder change since last display (ticks)",
            "FR %d, BL %d, BR %d", 0, 0, 0)
    }

    @Test fun `quiet driver and mechanism commands still control hardware without diagnostic reads`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad1.right_stick_button = true
        r.op.gamepad1.left_stick_y = -.75f
        r.op.gamepad1.left_bumper = true
        r.frame()
        verify(r.motors[0]).power = org.mockito.AdditionalMatchers.eq(.675, 1e-9)
        verify(r.motors[4]).power = -.8
        verify(r.motors[6]).power = .45
        verify(r.hub, never()).bulkData
        r.motors.take(6).forEach { verify(it, never()).currentPosition }
        r.motors.slice(4..5).forEach { verify(it, never()).velocity }
    }

    @Test fun `quiet timing reports publish only loop timing and skip logcat`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }, showDetails = false).apply { start() }
        r.profiler.record(LoopStage.LOOP_INTERVAL, 25_000_000)
        r.profiler.record(LoopStage.PANELS_TELEMETRY_UPDATE, 9_000_000)
        now = 1_000_000_000
        mockStatic(RobotLog::class.java).use { logs ->
            r.frame()
            verify(r.telemetry).addData("Timing: Loop interval",
                "avg=25.000 ms p95=25.000 ms p99=25.000 ms max=25.000 ms n=1 (tail n=1)")
            verify(r.telemetry, never()).addData(eq("Timing: Panels telemetry update"), anyString())
            logs.verifyNoInteractions()
        }
    }

    @Test fun `enabling timing details preserves the current window`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }, showDetails = false).apply { start() }
        r.profiler.record(LoopStage.PANELS_TELEMETRY_UPDATE, 9_000_000)
        r.op.gamepad1.right_stick_button = true
        r.frame()
        r.profiler.record(LoopStage.PANELS_TELEMETRY_UPDATE, 3_000_000)
        r.displayNanos += 200_000_000
        now = 1_000_000_000
        mockStatic(RobotLog::class.java).use { logs ->
            r.frame()
            verify(r.telemetry).addData("Timing: Panels telemetry update", "avg=6.000 ms p95=9.000 ms p99=9.000 ms max=9.000 ms n=2 (tail n=2)")
            logs.verify { RobotLog.ii(eq("BioBuzzLoop"), contains("Panels telemetry update: avg=6.000 ms")) }
        }
    }
}
