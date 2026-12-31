package org.firstinspires.ftc.teamcode.teleop

import com.pedropathing.math.Pose
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.hardware.DcMotor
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
import org.mockito.ArgumentMatchers.doubleThat
import org.mockito.Mockito.*

class TeleOpHardwareTest {
    @Test fun `hood starts at sixty percent and steps once per G2 press in both match modes`() {
        for (automatic in listOf(true, false)) {
            val rig = TeleOpTestRig(useMatchDefault = automatic)
            val servo = mock(ServoImplEx::class.java)
            `when`(rig.hardware.tryGet(Servo::class.java, "hood")).thenReturn(servo)
            val pad = rig.op.gamepad2
            pad.right_bumper = true
            rig.configure()
            verify(servo, never()).setPosition(anyDouble())
            rig.referenceBlocker()
            try {
                rig.op.onStartButtonPressed()
                verify(servo).position = 0.60
                rig.frame()
                pad.right_bumper = false
                rig.frame()
                pad.right_bumper = true
                rig.frame()
                rig.frame()
                verify(servo).position = 0.65
                pad.right_bumper = false
                rig.frame()
                pad.dpad_left = true
                rig.frame()
                verify(servo).position = 0.64
                pad.x = true
                rig.frame()
                verify(servo).position = 0.40
                verify(servo, times(4)).setPosition(anyDouble())
            } finally {
                rig.op.onStop()
            }
            verify(servo, times(2)).setPwmDisable()
        }
    }

    @Test fun `synchronous stop discards a fake beam packet and forces safe outputs`() {
        val rig = TeleOpTestRig(runFrameworkLoop = true, useMatchDefault = true)
        val beam = mock(DigitalChannel::class.java)
        `when`(rig.hardware.tryGet(DigitalChannel::class.java, "pollen1")).thenReturn(beam)
        `when`(rig.packet.isFake).thenReturn(true)
        rig.runLoops({ doReturn(true).`when`(rig.op).isStopRequested })
        verify(rig.hub).bulkData
        verify(beam, never()).state
        rig.motors.forEach { verify(it, atLeastOnce()).power = 0.0 }
    }

    @After fun cancelCommands() = CommandManager.cancelAll()

    @Test fun `flowers start retracted and first G1 Back press deploys them`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now })
        val left = mock(ServoImplEx::class.java)
        val right = mock(ServoImplEx::class.java)
        `when`(r.hardware.tryGet(Servo::class.java, "flowerLeft")).thenReturn(left)
        `when`(r.hardware.tryGet(Servo::class.java, "flowerRight")).thenReturn(right)
        r.start()
        verify(left).position = 0.80
        verify(right).position = 0.20

        now += 200_000_000L
        r.op.gamepad1.back = true
        r.frame()
        verify(left).setPosition(eq(0.55, 1e-9))
        verify(right).setPosition(eq(0.45, 1e-9))
        verify(left, never()).setPosition(0.508)
        verify(right, never()).setPosition(0.492)
        now += 200_000_000L
        r.frame()
        verify(left).position = 0.508
        verify(right).position = 0.492
        r.frame()
        verify(left, times(1)).position = 0.80
        verify(right, times(1)).position = 0.20

        now += 200_000_000L
        r.op.gamepad1.back = false
        r.frame()
        r.op.gamepad1.back = true
        r.frame()
        verify(left).setPosition(eq(0.758, 1e-9))
        verify(right).setPosition(eq(0.242, 1e-9))
        now += 200_000_000L
        r.frame()
        verify(left, times(2)).position = 0.80
        verify(right, times(2)).position = 0.20
        r.op.onStop()
    }

    @Test fun `G1 Back held through Start does not deploy the flowers`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now })
        val left = mock(ServoImplEx::class.java)
        val right = mock(ServoImplEx::class.java)
        `when`(r.hardware.tryGet(Servo::class.java, "flowerLeft")).thenReturn(left)
        `when`(r.hardware.tryGet(Servo::class.java, "flowerRight")).thenReturn(right)
        r.configure()

        r.op.gamepad1.back = true
        r.op.onWaitForStart()
        verify(left, never()).setPosition(anyDouble())
        verify(right, never()).setPosition(anyDouble())
        r.op.onStartButtonPressed()
        now += 200_000_000L
        r.frame()
        verify(left).position = 0.80
        verify(right).position = 0.20
        verify(left, never()).setPosition(0.508)
        verify(right, never()).setPosition(0.492)
        r.op.onStop()
    }

    @Test fun `G1 right trigger keeps collecting during shooter spinup in both modes`() {
        for (automatic in listOf(false, true)) {
            val r = TeleOpTestRig(useMatchDefault = automatic)
            r.configure()
            r.op.onStartButtonPressed()
            r.op.gamepad1.right_trigger = 0.5f
            try {
                r.frame()
                val power = 0.5
                verify(r.motors[6]).power = power
                verify(r.motors[7]).power = power
                verify(r.servo).position = 0.0

                r.clearHardware()
                r.op.gamepad1.right_bumper = true
                r.frame()
                verify(r.motors[4]).setPower(doubleThat { it > 0.0 })
                verify(r.motors[6], never()).setPower(anyDouble())
                verify(r.motors[7], never()).setPower(anyDouble())
                verify(r.servo, never()).setPosition(anyDouble())

                r.op.gamepad1.right_trigger = 0f
                r.frame()
                verify(r.motors[6]).power = 0.0
                verify(r.motors[7]).power = 0.0
            } finally {
                r.op.onStop()
            }
        }
    }

    @Test fun `match drive writes stick release before reading Pinpoint`() {
        val r = TeleOpTestRig(useMatchDefault = true).apply { start() }
        r.op.gamepad1.left_stick_y = -0.5f
        r.frame()
        r.clearHardware()

        r.op.gamepad1.left_stick_y = 0f
        r.op.gamepad1.right_bumper = true
        r.frame()

        val wheels = r.motors.take(4)
        val order = inOrder(*wheels.toTypedArray(), r.physical)
        wheels.forEach { order.verify(it).setPower(eq(0.0, 0.0)) }
        order.verify(r.physical).update()
    }

    @Test fun `quiet match driving skips explicit bulk transactions and limits idle Pinpoint polls`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }, useMatchDefault = true).apply { start() }
        r.frame()
        now += 5_000_000
        r.frame()

        verify(r.hub, never()).bulkData
        verify(r.hub, times(2)).clearBulkCache()
        verify(r.physical, times(1)).update()

        r.op.gamepad1.right_bumper = true
        r.frame()
        verify(r.hub).bulkData
        verify(r.physical, times(2)).update()

        r.op.gamepad1.right_bumper = false
        now += 20_000_000
        r.frame()
        verify(r.physical, times(3)).update()
    }

    @Test fun `TeleOp sets drive motors to brake on neutral`() {
        val r = TeleOpTestRig()
        r.configure()

        r.motors.take(4).forEach { verify(it).zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE }
    }

    @Test fun `manual match mode samples each enabled pollen beam once per frame`() {
        val rig = TeleOpTestRig()
        val beams = (1..4).map { index ->
            mock(DigitalChannel::class.java).also { beam ->
                `when`(rig.hardware.tryGet(DigitalChannel::class.java, "pollen$index"))
                    .thenReturn(beam)
            }
        }
        rig.start()
        rig.frame()
        beams.take(3).forEach { verify(it, times(1)).state }
        verify(beams.last(), never()).state
    }

    @Test fun `manual match telemetry shows unknown pollen slots before stable readings`() {
        val r = TeleOpTestRig().apply { start() }

        r.frame()

        verify(r.telemetry).addData("Pollen slots (1=flywheel -> 4=intake)", "[?] [?] [?] [?]")
        verify(r.telemetry).addData("Beam legend", "[X] occupied | [ ] empty | [?] unknown")
    }

    @Test fun `RB feeds at target RPM after blocker travel without trigger vision or pollen`() {
        for (automatic in listOf(true, false)) {
            var now = 0L
            val r = TeleOpTestRig(nanoTime = { now }, useMatchDefault = automatic)
            r.configure()
            try {
                r.op.onStartButtonPressed()
                val pad = r.op.gamepad1
                pad.right_bumper = true
                pad.right_trigger = 1f
                r.frame()
                verify(r.servo).position = 0.0
                verify(r.motors[6]).power = 1.0
                pad.right_trigger = 0f
                now += 20_000_000
                r.frame()
                verify(r.servo, never()).position = 0.92
                r.clearHardware()
                `when`(r.motors[0].velocity).thenReturn(1582.0 * 28 / 60)
                now += 20_000_000
                r.frame()
                verify(r.servo, never()).position = 0.92
                `when`(r.motors[0].velocity).thenReturn(1600.0 * 28 / 60)
                now += 20_000_000
                r.frame()
                verify(r.servo).position = 0.92
                now += 699_000_000
                r.frame()
                verify(r.motors[6], never()).power = 1.0
                now += 1_000_000
                r.frame()
                verify(r.motors[6]).power = 1.0
                verify(r.motors[7]).power = 1.0
                pad.right_bumper = false
                now += 20_000_000
                r.frame()
                verify(r.servo).position = 0.0
                verify(r.motors[6]).power = 0.0
            } finally {
                r.op.onStop()
            }
        }
    }

    @Test fun `TeleOp setup and STOP before Start never command blocker`() {
        val r = TeleOpTestRig()
        r.configure()
        verify(r.servo, never()).setPosition(anyDouble())
        r.op.onStop()
        verify(r.servo, never()).setPosition(anyDouble())
    }

    @Test fun `TeleOp Start closes blocker without G2 confirmation and STOP cancels updates`() {
        val r = TeleOpTestRig()
        r.configure()
        verify(r.servo, never()).setPosition(anyDouble())
        try {
            r.op.onStartButtonPressed()
            verify(r.servo).position = 0.0
        } finally {
            r.op.onStop()
        }
        verify(r.servo).position = 0.0
    }

    @Test fun `hold and hive save share one physical snapshot and computation and telemetry use caches`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad1.y = true
        r.op.gamepad1.x = true
        r.op.gamepad1.b = true
        r.read()
        val order = inOrder(r.hub, r.motors[0], r.physical)
        order.verify(r.hub).bulkData
        order.verify(r.motors[0]).currentPosition
        order.verify(r.physical).update()
        verify(r.physical, times(1)).state()
        r.clearHardware()
        r.compute()
        r.verifyNoHardware()
        r.commit()
        verify(r.motors[4]).power = eq(0.365, 1e-9)
        verify(r.motors[5]).power = eq(0.365, 1e-9)
        verifyNoInteractions(r.servo)
        verifyNoMoreInteractions(*r.motors.toTypedArray(), r.servo, r.physical, r.hub)
        verify(r.telemetry).addData("Shooting position hold", true)

        r.op.gamepad1.y = false
        r.op.gamepad1.x = false
        r.pose = Pose(0.0, 5.0, 0.0)
        r.op.gamepad2.y = true
        r.displayNanos += 100_000_000
        r.frame()
        verify(r.telemetry).addData("Blue Hive Heading (rad)", -Math.PI / 2)
        verify(r.motors[0]).power = eq(0.315, 1e-9)
    }

    @Test fun `idle loops between telemetry frames skip diagnostic hub and encoder reads`() {
        val r = TeleOpTestRig().apply { start() }
        r.frame()
        verify(r.hub).bulkData
        r.motors.take(6).filterIndexed { index, _ -> index != 4 }.forEach { verify(it).currentPosition }
        verify(r.motors[4], never()).currentPosition

        r.clearHardware()
        r.displayNanos = 10_000_000L
        r.frame()
        verify(r.hub).clearBulkCache()
        verify(r.hub, never()).bulkData
        r.motors.take(6).forEach { verify(it, never()).currentPosition }
        r.motors.slice(4..5).forEach { verify(it, never()).velocity }
        verify(r.physical).update()

        r.clearHardware()
        r.displayNanos = 100_000_000L
        r.frame()
        verify(r.hub).bulkData
        r.motors.take(6).filterIndexed { index, _ -> index != 4 }.forEach { verify(it).currentPosition }
        verify(r.motors[4], never()).currentPosition
    }

    @Test fun `LQR starts on a non-display frame with fresh primary velocity only`() {
        val r = TeleOpTestRig().apply { start() }
        r.frame()
        r.clearHardware()
        r.displayNanos = 10_000_000L
        r.op.gamepad1.right_bumper = true
        r.frame()
        val order = inOrder(r.hub, r.motors[0])
        order.verify(r.hub).bulkData
        order.verify(r.motors[0]).velocity
        r.motors.take(6).forEach { verify(it, never()).currentPosition }
        verify(r.motors[4], never()).velocity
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
            verify(r.servo, never()).setPosition(anyDouble())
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
        verify(r.servo, never()).setPosition(anyDouble())
        verify(r.hub).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
    }

    @Test fun `bulk transaction time is recorded before feedback getter decoding`() {
        var now = 0L
        val r = TeleOpTestRig(nanoTime = { now }).apply { start() }
        `when`(r.hub.bulkData).thenAnswer { now += 7_000_000; r.packet }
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
        r.pose = Pose(0.0, -1.0 / 0.0254, 0.0)
        r.frame()
        clearInvocations(r.telemetry)
        val pose = RobotPose(0.0, -1.0, 0.0)
        val packet = SnapScriptPacket(Vec3(0.0, -1.0, .4), pose, 0.0, 0.0, 10.0, false)
        val capture = SnapScriptBridge.monotonicMillis()
        `when`(camera.read()).thenReturn(SnapVisionFrame(packet, capture, uncertaintyMillis = 0.0, receivedMillis = capture))
        r.op.gamepad1.dpad_right = true
        r.op.gamepad1.left_stick_y = -.4f
        r.op.gamepad1.left_stick_x = .2f
        r.op.gamepad1.right_bumper = true
        r.displayNanos += 100_000_000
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
        r.displayNanos += 100_000_000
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
