package org.firstinspires.ftc.teamcode.teleop

import com.pedropathing.math.Pose
import dev.nextftc.core.commands.CommandManager
import org.firstinspires.ftc.teamcode.autodog.Aim
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.DrivePower
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DigitalChannel
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Test
import org.mockito.AdditionalMatchers.eq
import org.mockito.ArgumentCaptor
import org.mockito.Mockito.*

/** Auto Dog chase inside BioBuzzTeleOp: gamepad 2 A drives onto the target with the intake on. */
class AutoDogTeleOpTest {
    @After fun cancelCommands() = CommandManager.cancelAll()

    private val ball = Aim(1.0, 1.0, 0.5, "ball", 7, 1, 'Y', listOf(7))

    private fun dog(power: DrivePower?, aim: Aim?): TeleOpAutoDog = mock(TeleOpAutoDog::class.java).also {
        `when`(it.chasePower()).thenReturn(power)
        `when`(it.aim).thenReturn(aim)
        `when`(it.describeTarget()).thenReturn("test target")
    }

    private fun lastPower(motor: com.qualcomm.robotcore.hardware.DcMotorEx): Double {
        val captor = ArgumentCaptor.forClass(Double::class.java)
        verify(motor, atLeastOnce()).power = captor.capture()
        return captor.value
    }

    @Test fun `holding G2 A drives onto the target with the intake on`() {
        val r = TeleOpTestRig(autoDog = dog(DrivePower(0.3, 0.0, 0.0), ball)).apply { start() }
        r.op.gamepad2.a = true
        r.frame()
        val wheels = r.motors.take(4).map { lastPower(it) }
        wheels.forEach { assertEquals(wheels[0], it, 1e-9) }
        assert(wheels[0] > 0.0) { "chase should drive forward, got $wheels" }
        verify(r.motors[6]).power = eq(AutoDogTuning.intakePower, 1e-9)
        verify(r.telemetry).addData("Auto dog (hold G2 A)", "%s: %s", "CHASING", "test target")
    }

    @Test fun `driver sticks take control back from the chase`() {
        val chased = TeleOpTestRig(autoDog = dog(DrivePower(0.0, 0.0, 0.4), ball)).apply { start() }
        chased.op.gamepad2.a = true
        chased.op.gamepad1.left_stick_y = -.75f
        chased.frame()
        // Same as the plain manual drive test: full manual forward, no chase turn.
        verify(chased.motors[0]).power = eq(.675, 1e-9)
        verify(chased.motors[1]).power = eq(.675, 1e-9)
        verify(chased.motors[6], never()).power = eq(AutoDogTuning.intakePower, 1e-9)
    }

    @Test fun `with no target the chase holds the robot still and leaves the intake off`() {
        val r = TeleOpTestRig(autoDog = dog(null, null)).apply { start() }
        r.op.gamepad2.a = true
        r.frame()
        r.motors.take(4).forEach { verify(it, never()).power = doubleThat { p -> p != 0.0 } }
        verify(r.motors[6], never()).power = doubleThat { p -> p != 0.0 }
    }

    @Test fun `G1 A still stops the intake during a chase`() {
        val r = TeleOpTestRig(autoDog = dog(DrivePower(0.3, 0.0, 0.0), ball)).apply { start() }
        r.op.gamepad2.a = true
        r.op.gamepad1.a = true
        r.frame()
        verify(r.motors[6], never()).power = doubleThat { p -> p != 0.0 }
    }

    @Test fun `releasing G2 A returns to manual drive`() {
        val r = TeleOpTestRig(autoDog = dog(DrivePower(0.3, 0.0, 0.0), ball)).apply { start() }
        r.op.gamepad2.a = true
        r.frame()
        r.op.gamepad2.a = false
        r.displayNanos += 100_000_000
        r.frame()
        r.motors.take(4).forEach { assertEquals(0.0, lastPower(it), 1e-9) }
        assertEquals(0.0, lastPower(r.motors[6]), 1e-9)
    }

    @Test fun `without the ball camera G2 A changes nothing`() {
        val r = TeleOpTestRig().apply { start() }
        r.op.gamepad2.a = true
        r.frame()
        r.motors.take(4).forEach { verify(it, never()).power = doubleThat { p -> p != 0.0 } }
        verify(r.telemetry, never()).addData(eq("Auto dog (hold G2 A)"), anyString(), any(), any())
    }

    @Test fun `Sideswipe chases with fresh pose and yields to shots and sticks in the same frame`() {
        val camera = dog(DrivePower(0.3, 0.0, 0.0), ball)
        val r = TeleOpTestRig(autoDog = camera, useMatchDefault = true).apply { start() }
        r.op.gamepad2.a = true
        r.frame()
        r.frame()
        verify(r.physical, times(2)).update()
        verify(camera, times(2)).chasePower()
        verify(r.motors[6]).power = eq(AutoDogTuning.intakePower, 1e-9)
        r.op.gamepad1.right_bumper = true
        r.frame()
        assertEquals(0.0, lastPower(r.motors[0]), 1e-9)
        assertEquals(0.0, lastPower(r.motors[6]), 1e-9)
        r.op.gamepad1.right_bumper = false
        r.op.gamepad1.left_stick_y = -.75f
        r.frame()
        assertEquals(.675, lastPower(r.motors[0]), 1e-9)
        verify(camera, times(2)).chasePower()
        r.op.onStop()
        verify(camera).close()
    }

    @Test fun `chassis aim still reads the HIVE toggle during a chase`() {
        val r = TeleOpTestRig(autoDog = dog(DrivePower(0.3, 0.0, 0.0), ball)).apply { start() }
        r.op.gamepad2.a = true
        r.op.gamepad1.dpad_right = true
        r.frame()
        verify(r.telemetry).addData("HIVE tracking (G1 D-pad right)", true)
        verify(r.motors[6]).power = eq(AutoDogTuning.intakePower, 1e-9)
    }

    @Test fun `a chase between chassis shots clears manual HIVE takeover`() {
        val r = TeleOpTestRig(autoDog = dog(DrivePower(0.3, 0.0, 0.0), ball)).apply { start() }
        r.op.gamepad1.right_bumper = true
        r.op.gamepad1.dpad_right = true
        r.frame()
        r.op.gamepad1.dpad_right = false
        r.op.gamepad1.right_stick_x = .2f
        r.frame()
        r.op.gamepad1.right_stick_x = 0f
        r.op.gamepad1.right_bumper = false
        r.op.gamepad2.a = true
        r.frame()
        clearInvocations(r.telemetry)
        r.op.gamepad1.right_bumper = true
        r.displayNanos += 100_000_000L
        r.frame()
        verify(r.telemetry).addData("Shooting position hold", true)
    }

    @Test fun `saving during an invalid chase pose keeps the last good HIVE location`() {
        val r = TeleOpTestRig(autoDog = dog(DrivePower(0.3, 0.0, 0.0), ball)).apply { start() }
        r.op.gamepad1.x = true
        r.frame()
        r.op.gamepad1.x = false
        r.frame()
        r.op.gamepad2.a = true
        r.pose = Pose(Double.NaN, 0.0, 0.0)
        r.op.gamepad1.x = true
        r.frame()
        r.op.gamepad2.a = false
        r.pose = Pose(0.0, 5.0, 0.0)
        r.op.gamepad2.y = true
        r.displayNanos += 100_000_000L
        r.frame()
        verify(r.telemetry).addData("Blue Hive Heading (rad)", -Math.PI / 2)
    }

    @Test fun `a lost Pinpoint stops an active chase on that frame`() {
        val camera = dog(DrivePower(0.3, 0.0, 0.0), ball)
        val r = TeleOpTestRig(autoDog = camera, useMatchDefault = true).apply { start() }
        r.op.gamepad2.a = true
        r.frame()
        val pinpoint = r.hardware.get(GoBildaPinpointDriver::class.java, "pinpoint")
        `when`(pinpoint.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.CALIBRATING)
        r.displayNanos += 200_000_000
        r.frame()
        verify(camera, times(1)).chasePower()
        verify(r.telemetry).addData("Auto dog (hold G2 A)", "%s: %s", "STOPPED (Pinpoint unavailable)", "test target")
        assertEquals(0.0, lastPower(r.motors[0]), 1e-9)
        assertEquals(0.0, lastPower(r.motors[6]), 1e-9)
    }

    @Test fun `full Sideswipe beams stop chase drive and intake together`() {
        var now = 0L
        val camera = dog(DrivePower(0.3, 0.0, 0.0), ball)
        val r = TeleOpTestRig(autoDog = camera, nanoTime = { now }, useMatchDefault = true)
        for (i in 1..3) {
            val beam = mock(DigitalChannel::class.java)
            `when`(r.hardware.tryGet(DigitalChannel::class.java, "pollen$i")).thenReturn(beam)
            `when`(beam.state).thenReturn(false)
        }
        r.start()
        r.op.gamepad2.a = true
        r.frame()
        now += 60_000_000
        r.frame()
        assertEquals(0.0, lastPower(r.motors[0]), 1e-9)
        assertEquals(0.0, lastPower(r.motors[6]), 1e-9)
    }
}
