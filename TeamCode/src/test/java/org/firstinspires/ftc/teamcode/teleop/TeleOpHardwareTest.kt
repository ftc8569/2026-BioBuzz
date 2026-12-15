package org.firstinspires.ftc.teamcode.teleop

import com.pedropathing.math.Pose
import com.qualcomm.hardware.lynx.LynxModule
import dev.nextftc.core.commands.CommandManager
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.SnapScriptPacket
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import org.firstinspires.ftc.teamcode.vision.SnapVisionFrame
import org.firstinspires.ftc.teamcode.vision.Vec3
import org.junit.After
import org.junit.Assert.*
import org.junit.Test
import org.mockito.AdditionalMatchers.eq
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*

class TeleOpHardwareTest {
    @After fun cancelCommands() = CommandManager.cancelAll()

    @Test fun `TeleOp setup and STOP before Start never command blocker`() {
        val r = TeleOpTestRig()
        r.configure()
        verify(r.servo, never()).setPosition(anyDouble())
        r.op.onStop()
        verify(r.servo, never()).setPosition(anyDouble())
    }

    @Test fun `TeleOp Start closes blocker and normal STOP still closes it`() {
        val r = TeleOpTestRig()
        r.configure()
        verify(r.servo, never()).setPosition(anyDouble())
        try {
            r.op.onStartButtonPressed()
            verify(r.servo).position = 0.78
        } finally {
            r.op.onStop()
        }
        verify(r.servo, atLeast(2)).position = 0.78
    }

    @Test fun `hold and hive save share one physical snapshot and computation and telemetry use caches`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad1.y = true
        r.op.gamepad1.x = true
        r.op.gamepad1.b = true
        r.read()
        val order = inOrder(r.hub, r.motors[4], r.physical)
        order.verify(r.hub).bulkData
        order.verify(r.motors[4]).currentPosition
        order.verify(r.physical).update()
        verify(r.physical, times(1)).state()
        r.clearHardware()
        r.compute()
        r.verifyNoHardware()
        r.commit()
        verify(r.motors[4]).power = eq(0.72, 1e-9)
        verify(r.motors[5]).power = eq(0.72, 1e-9)
        verify(r.servo).position = 0.65
        verifyNoMoreInteractions(*r.motors.toTypedArray(), r.servo, r.physical, r.hub)
        verify(r.telemetry).addData("Shooting position hold", true)

        r.op.gamepad1.y = false
        r.op.gamepad1.x = false
        r.pose = Pose(0.0, 5.0, 0.0)
        r.op.gamepad2.y = true
        r.displayNanos += 50_000_000
        r.frame()
        verify(r.telemetry).addData("Blue Hive Heading (rad)", -Math.PI / 2)
        verify(r.motors[0]).power = eq(0.315, 1e-9)
    }

    @Test fun `idle loops between telemetry frames skip diagnostic hub and encoder reads`() {
        val r = TeleOpTestRig().apply { start() }
        r.frame()
        verify(r.hub).bulkData
        r.motors.take(6).forEach { verify(it).currentPosition }

        r.clearHardware()
        r.displayNanos = 10_000_000L
        r.frame()
        verifyNoInteractions(r.hub)
        r.motors.take(6).forEach { verify(it, never()).currentPosition }
        r.motors.slice(4..5).forEach { verify(it, never()).velocity }
        verify(r.physical).update()

        r.clearHardware()
        r.displayNanos = 50_000_000L
        r.frame()
        verify(r.hub).bulkData
        r.motors.take(6).forEach { verify(it).currentPosition }
    }

    @Test fun `LQR starts on a non-display frame with fresh primary velocity only`() {
        val r = TeleOpTestRig().apply { start() }
        r.frame()
        r.clearHardware()
        r.displayNanos = 10_000_000L
        r.op.gamepad1.right_bumper = true
        r.frame()
        val order = inOrder(r.hub, r.motors[4])
        order.verify(r.hub).bulkData
        order.verify(r.motors[4]).velocity
        r.motors.take(6).forEach { verify(it, never()).currentPosition }
        verify(r.motors[5], never()).velocity
    }

    @Test fun `manual hold manual handoff uses one output cache without an intermediate zero write`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad1.left_stick_y = -0.5f
        r.frame()
        r.motors.take(4).forEach { verify(it).power = 0.45 }
        r.clearHardware()
        r.op.gamepad1.y = true
        r.read()
        r.clearHardware()
        r.compute()
        r.verifyNoHardware()
        r.commit()
        r.motors.take(4).forEach { verify(it, times(1)).power = 0.0 }
        r.clearHardware()
        r.op.gamepad1.y = false
        r.frame()
        r.motors.take(4).forEach { verify(it, times(1)).power = 0.45 }
    }

    @Test fun `stop attempts every actuator even when one motor rejects its stop`() {
        for (failedIndex in 0..7) {
            val r = TeleOpTestRig().apply { start() }
            doThrow(IllegalStateException("disconnected")).`when`(r.motors[failedIndex]).power = 0.0
            assertThrows(Exception::class.java) { r.op.onStop() }
            r.motors.filterIndexed { index, _ -> index != failedIndex }.forEach { verify(it).power = 0.0 }
            verify(r.servo).position = 0.78
        }
    }

    @Test fun `stop restores cache mode and stops remaining hardware after a linkage error`() {
        val r = TeleOpTestRig().apply { start() }
        val disconnected = LinkageError("FTC driver unavailable")
        doAnswer { throw disconnected }.`when`(r.motors[0]).power = 0.0

        val failure = assertThrows(LinkageError::class.java) { r.op.onStop() }

        assertSame(disconnected, failure)
        verify(r.motors[4]).power = 0.0
        verify(r.motors[6]).power = 0.0
        verify(r.servo).position = 0.78
        verify(r.hub).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
    }

    @Test fun `bulk transaction time is recorded before feedback getter decoding`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }).apply { start() }
        `when`(r.hub.bulkData).thenAnswer { now += 7_000_000; null }
        r.read()
        now += 1_000_000_000
        val samples = r.profiler.snapshotIfDue()!!.associateBy { it.stage }
        assertEquals(7.0, samples.getValue(LoopStage.BULK_READ).averageMs, 0.0)
        assertEquals(0.0, samples.getValue(LoopStage.SHOOTER_ENCODERS).averageMs, 0.0)
    }

    @Test fun `hive tracking preserves translation while shooting and pauses turn on vision loss`() {
        val camera = mock(SnapScriptVision::class.java)
        val noVision = SnapVisionFrame()
        `when`(camera.read()).thenReturn(noVision)
        val r = TeleOpTestRig(camera).apply { start() }
        r.frame()
        clearInvocations(r.telemetry)
        val pose = RobotPose(0.0, -1.0, 0.0)
        val packet = SnapScriptPacket(Vec3(0.0, -1.0, .4), pose, 0.0, 0.0, 10.0, false)
        val capture = SnapScriptBridge.monotonicMillis()
        `when`(camera.read()).thenReturn(SnapVisionFrame(packet, capture, uncertaintyMillis = 0.0))
        r.op.gamepad1.dpad_right = true
        r.op.gamepad1.left_stick_y = -.4f
        r.op.gamepad1.left_stick_x = .2f
        r.op.gamepad1.right_bumper = true
        r.displayNanos += 50_000_000
        r.read()
        r.clearHardware()
        r.compute()
        r.verifyNoHardware()
        r.commit()
        verify(r.telemetry).addData("Shooting position hold", false)
        // Translation alone gives equal diagonal powers. Heading lock separates them.
        val frontLeft = org.mockito.ArgumentCaptor.forClass(Double::class.javaObjectType)
        val backRight = org.mockito.ArgumentCaptor.forClass(Double::class.javaObjectType)
        verify(r.motors[0]).power = frontLeft.capture()
        verify(r.motors[3]).power = backRight.capture()
        assertNotEquals(frontLeft.value, backRight.value)
        assertEquals(.54, (frontLeft.value + backRight.value) / 2, 1e-6)

        `when`(camera.read()).thenReturn(noVision)
        r.op.gamepad1.dpad_right = false
        r.displayNanos += 50_000_000
        r.clearHardware()
        clearInvocations(r.telemetry)
        r.frame()
        verify(r.telemetry).addData("Shooting position hold", false)
        verify(r.motors[0]).power = eq(.54, 1e-6)
        verify(r.motors[3]).power = eq(.54, 1e-6)
    }

    @Test fun `manual takeover from hive tracking keeps driving through remainder of shot`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad1.dpad_right = true
        r.op.gamepad1.left_stick_y = -.4f
        r.op.gamepad1.right_bumper = true
        r.frame()
        verify(r.motors[0]).power = eq(.36, 1e-6)

        r.clearHardware()
        r.op.gamepad1.dpad_right = false
        r.op.gamepad1.right_stick_x = .2f
        r.frame()
        verify(r.motors[0]).power = eq(.54, 1e-6)

        r.clearHardware()
        r.op.gamepad1.right_stick_x = 0f
        r.frame()
        verify(r.motors[0]).power = eq(.36, 1e-6)
    }
}
