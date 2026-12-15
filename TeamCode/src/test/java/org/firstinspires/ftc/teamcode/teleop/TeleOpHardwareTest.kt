package org.firstinspires.ftc.teamcode.teleop

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.*
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType
import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.Subsytem.*
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*
import org.mockito.ArgumentMatchers.anyDouble

class TeleOpHardwareTest {
    private class Rig(val started: Boolean = true) {
        val map = mock(HardwareMap::class.java)
        val names = listOf("driveFL", "driveFR", "driveBL", "driveBR", "shooter1", "shooter2", "intake1", "intake2")
        val motors = names.map { name -> mock(DcMotorEx::class.java).also {
            `when`(map.get(DcMotor::class.java, name)).thenReturn(it)
            `when`(map.get(DcMotorEx::class.java, name)).thenReturn(it)
            val type = mock(MotorConfigurationType::class.java)
            `when`(type.ticksPerRev).thenReturn(28.0)
            `when`(it.motorType).thenReturn(type)
            val controller = mock(DcMotorController::class.java)
            `when`(controller.connectionInfo).thenReturn("USB module 1")
            `when`(it.controller).thenReturn(controller)
        } }
        val servo = mock(Servo::class.java)
        val hub = mock(LynxModule::class.java)
        val physical = mock(Localizer::class.java)
        val op = BioBuzzTeleOp()
        val drive: DriveSubsystem
        val shooter: ShooterSubsystem
        init {
            `when`(map.get(Servo::class.java, "blocker")).thenReturn(servo)
            `when`(map.getAll(VoltageSensor::class.java)).thenReturn(emptyList())
            `when`(physical.state()).thenReturn(MotionState.ofVelocity(Pose.zero(), Velocity.zero()))
            op.gamepad1 = Gamepad()
            op.gamepad2 = Gamepad()
            op.telemetry = mock(Telemetry::class.java)
            var displayClock = 0L
            set("telemetryRefresh", TelemetryRefresh { displayClock += 50_000_000; displayClock })
            drive = DriveSubsystem(map).also { it.enablePhasedIo() }
            shooter = ShooterSubsystem(map) { 0L }.also { it.enablePhasedIo() }
            val intake = IntakeSubsystem(map).also { it.enablePhasedIo() }
            set("drive", drive); set("shooter", shooter); set("intake", intake)
            set("driveMotors", motors.take(4)); set("pinpoint", physical)
            `when`(hub.connectionInfo).thenReturn("USB module 1")
            set("bulkInputReader", BulkInputReader(listOf(hub), listOf(motors[4]), motors.take(6)))
            val snapshot = field("snapshotLocalizer") as SnapshotLocalizer
            set("shootingDriveHold", ShootingDriveHold(Constants.create(snapshot, BufferedMecanum { p, t -> drive.requestWheelPowers(p,t) })))
            set("hardwareFrame", HardwareFrame({ call("readInputs") }, { call("writeOutputs") }))
            if (started) { shooter.startBlockerControl(); clearHardware() }
        }
        fun set(name: String, value: Any) = BioBuzzTeleOp::class.java.getDeclaredField(name).apply { isAccessible = true }.set(op, value)
        fun field(name: String): Any = BioBuzzTeleOp::class.java.getDeclaredField(name).apply { isAccessible = true }.get(op)!!
        fun call(name: String) = BioBuzzTeleOp::class.java.getDeclaredMethod(name).apply { isAccessible = true }.invoke(op)
        fun read() = (field("hardwareFrame") as HardwareFrame).begin()
        fun compute() { call("updateDrive"); call("updateMechanisms") }
        fun clearHardware() = clearInvocations(*motors.toTypedArray(), servo, physical, hub)
        fun verifyNoHardware() = verifyNoInteractions(*motors.toTypedArray(), servo, physical, hub)
    }

    @Test fun `TeleOp setup and STOP before Start never command blocker`() {
        val r = Rig(started = false)
        verify(r.servo, never()).setPosition(anyDouble())
        r.op.onStop()
        verify(r.servo, never()).setPosition(anyDouble())
    }

    @Test fun `TeleOp Start closes blocker and normal STOP still closes it`() {
        val r = Rig(started = false)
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
        val r = Rig()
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
        r.op.onUpdate()
        verify(r.motors[4]).power = org.mockito.AdditionalMatchers.eq(0.72, 1e-9)
        verify(r.servo).position = 0.65
        clearInvocations(*r.motors.toTypedArray(), r.servo)
        // Render again without a frame commit, to prove getters themselves are cache-only.
        r.set("hardwareFrame", HardwareFrame({}, {}))
        (r.field("hardwareFrame") as HardwareFrame).begin()
        r.op.captureControls()
        r.op.onUpdate()
        r.verifyNoHardware()
    }

    @Test fun `idle loops between telemetry frames skip diagnostic hub and encoder reads`() {
        val r = Rig()
        var now = 0L
        r.set("telemetryRefresh", TelemetryRefresh { now })
        r.read(); r.compute(); r.op.onUpdate()
        verify(r.hub).bulkData
        r.motors.take(6).forEach { verify(it).currentPosition }

        r.clearHardware()
        now = 10_000_000L
        r.read(); r.compute(); r.op.onUpdate()
        verifyNoInteractions(r.hub)
        r.motors.take(6).forEach { verify(it, never()).currentPosition }
        r.motors.slice(4..5).forEach { verify(it, never()).velocity }
        verify(r.physical).update()

        r.clearHardware()
        now = 50_000_000L
        r.read(); r.compute(); r.op.onUpdate()
        verify(r.hub).bulkData
        r.motors.take(6).forEach { verify(it).currentPosition }
    }

    @Test fun `LQR starts on a non-display frame with fresh primary velocity only`() {
        val r = Rig()
        var now = 0L
        r.set("telemetryRefresh", TelemetryRefresh { now })
        r.read(); r.compute(); r.op.onUpdate()
        r.clearHardware()
        now = 10_000_000L
        r.op.gamepad1.right_bumper = true
        r.read(); r.compute(); r.op.onUpdate()
        val order = inOrder(r.hub, r.motors[4])
        order.verify(r.hub).bulkData
        order.verify(r.motors[4]).velocity
        r.motors.take(6).forEach { verify(it, never()).currentPosition }
        verify(r.motors[5], never()).velocity
    }

    @Test fun `manual hold manual handoff uses one output cache without an intermediate zero write`() {
        val r = Rig()
        r.op.gamepad1.left_stick_y = -0.5f
        r.read(); r.compute(); r.op.onUpdate()
        r.motors.take(4).forEach { verify(it).power = 0.45 }
        r.clearHardware()
        r.op.gamepad1.y = true
        r.read(); r.clearHardware(); r.compute(); r.verifyNoHardware(); r.op.onUpdate()
        r.motors.take(4).forEach { verify(it, times(1)).power = 0.0 }
        r.clearHardware()
        r.op.gamepad1.y = false
        r.read(); r.clearHardware(); r.compute(); r.op.onUpdate()
        r.motors.take(4).forEach { verify(it, times(1)).power = 0.45 }
    }

    @Test fun `stop attempts every actuator even when one motor rejects its stop`() {
        for (failedIndex in 0..7) {
            val r = Rig()
            doThrow(IllegalStateException("disconnected")).`when`(r.motors[failedIndex]).power = 0.0
            assertThrows(Exception::class.java) { r.op.onStop() }
            r.motors.filterIndexed { index, _ -> index != failedIndex }.forEach { verify(it).power = 0.0 }
            verify(r.servo).position = 0.78
        }
    }

    @Test fun `stop restores cache mode and stops remaining hardware after a linkage error`() {
        val r = Rig()
        `when`(r.hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.AUTO)
        (r.field("bulkCaching") as HubBulkCaching).enableManual(listOf(r.hub))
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
        val r = Rig()
        var now = 0L
        val profiler = org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler { now }
        r.set("profiler", profiler)
        r.shooter.loopProfiler = profiler
        `when`(r.hub.bulkData).thenAnswer { now += 7_000_000; null }
        r.read()
        now += 1_000_000_000
        val samples = profiler.snapshotIfDue()!!
        val bulk = samples.first { it.stage.label == "Hub bulk read transactions" }
        assertEquals(7.0, bulk.averageMs, 0.0)
        val decode = samples.first { it.stage == org.firstinspires.ftc.teamcode.diagnostics.LoopStage.SHOOTER_ENCODERS }
        assertEquals(0.0, decode.averageMs, 0.0)
    }

    @Test fun `hive tracking preserves translation while shooting and pauses turn on vision loss`() {
        val r=Rig()
        val lock=mock(PedroHiveHeadingLock::class.java)
        `when`(lock.calculate(anyDouble(),anyDouble(),anyDouble())).thenReturn(com.pedropathing.drivetrain.DrivePowers(.4,-.2,.2))
        r.set("hiveHeadingLock",lock)
        r.op.gamepad1.dpad_right=true
        r.op.gamepad1.left_stick_y=-.4f
        r.op.gamepad1.left_stick_x=.2f
        r.op.gamepad1.right_bumper=true
        r.read();r.clearHardware()
        val pose=org.firstinspires.ftc.teamcode.vision.RobotPose(0.0,-1.0,0.0)
        val packet=org.firstinspires.ftc.teamcode.vision.SnapScriptPacket(
            org.firstinspires.ftc.teamcode.vision.Vec3(0.0,-1.0,.4),pose,0.0,0.0,10.0,false)
        r.set("visionPoseForAim",pose)
        r.set("hiveVisionFrame",org.firstinspires.ftc.teamcode.vision.SnapVisionFrame(packet=packet))
        r.compute();r.verifyNoHardware()
        assertFalse((r.field("shootingDriveHold") as ShootingDriveHold).active)
        assertEquals(.72,r.drive.commandedPowerMagnitude,1e-6)
        verify(lock).calculate(anyDouble(),anyDouble(),anyDouble())
        r.op.gamepad1.dpad_right=false
        r.read();clearInvocations(lock);r.compute()
        verifyNoInteractions(lock)
        assertFalse((r.field("shootingDriveHold") as ShootingDriveHold).active)
        assertEquals(.54,r.drive.commandedPowerMagnitude,1e-6)
    }

    @Test fun `manual takeover from hive tracking keeps driving through remainder of shot`() {
        val r=Rig()
        r.op.gamepad1.dpad_right=true
        r.op.gamepad1.left_stick_y=-.4f
        r.op.gamepad1.right_bumper=true
        r.read();r.compute()
        assertFalse((r.field("shootingDriveHold") as ShootingDriveHold).active)
        r.op.gamepad1.dpad_right=false
        r.op.gamepad1.right_stick_x=.2f
        r.read();r.compute()
        assertFalse((r.field("shootingDriveHold") as ShootingDriveHold).active)
        assertTrue(r.drive.commandedPowerMagnitude>.4)
        r.op.gamepad1.right_stick_x=0f
        r.read();r.compute()
        assertFalse((r.field("shootingDriveHold") as ShootingDriveHold).active)
    }

}
