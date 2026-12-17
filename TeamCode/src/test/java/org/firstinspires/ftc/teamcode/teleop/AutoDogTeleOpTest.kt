package org.firstinspires.ftc.teamcode.teleop

import dev.nextftc.core.commands.CommandManager
import org.firstinspires.ftc.teamcode.autodog.Aim
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.DrivePower
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog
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
        r.displayNanos += 50_000_000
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
}
