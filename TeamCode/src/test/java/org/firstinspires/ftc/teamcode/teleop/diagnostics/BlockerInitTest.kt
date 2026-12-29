package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.hardware.*
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.junit.Test
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.mockito.ArgumentCaptor
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*

class BlockerInitTest {
    private fun diagnostic(motorDiagnostic: Boolean, hub: LynxModule? = null): Pair<OpMode, ServoImplEx> {
        val map = mock(HardwareMap::class.java)
        val servo = mock(ServoImplEx::class.java)
        `when`(map.get(Servo::class.java, "blocker")).thenReturn(servo)
        `when`(map.getAll(LynxModule::class.java)).thenReturn(listOfNotNull(hub))
        for (name in listOf("shooter1", "shooter2", "driveFL"))
            `when`(map.get(DcMotorEx::class.java, name)).thenReturn(mock(DcMotorEx::class.java, RETURNS_DEEP_STUBS))
        val op: OpMode = if (motorDiagnostic) ShooterMotorDiagnosticTeleOp() else BlockerDiagnosticTeleOp()
        op.hardwareMap = map
        op.telemetry = mock(Telemetry::class.java)
        op.gamepad1 = Gamepad()
        op.gamepad2 = Gamepad()
        return op to servo
    }

    @Test fun `both diagnostics configure the interior PWM endpoints before issuing position commands`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic)
            op.init()
            op.init_loop()
            op.gamepad2.y = true
            op.init_loop()
            verify(servo, never()).setPosition(anyDouble())
            op.start()
            val calls = inOrder(servo)
            val range = ArgumentCaptor.forClass(PwmControl.PwmRange::class.java)
            calls.verify(servo).pwmRange = range.capture()
            assertEquals(500.0, range.value.usPulseLower, 0.0)
            assertEquals(2500.0, range.value.usPulseUpper, 0.0)
            calls.verify(servo).position = 0.78
        }
    }

    @Test fun `diagnostics leave blocker untouched on INIT and STOP before Start`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic)
            op.init()
            verify(servo, never()).setPosition(anyDouble())
            op.stop()
            verify(servo, never()).setPosition(anyDouble())
        }
    }

    @Test fun `holding Y before INIT does not confirm either diagnostic`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic)
            op.gamepad2.y = true
            op.init()
            repeat(3) { op.init_loop() }
            op.start()
            op.gamepad1.b = true
            op.loop()
            op.stop()
            verify(servo, never()).setPosition(anyDouble())
        }
    }

    @Test fun `neither diagnostic moves the blocker without INIT confirmation`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic)
            op.init()
            op.init_loop()
            op.start()
            op.gamepad2.y = true // Too late to confirm.
            op.gamepad1.b = true
            op.loop()
            op.stop()
            verify(servo, never()).setPosition(anyDouble())
            for (name in listOf("shooter1", "shooter2")) {
                verify(op.hardwareMap.get(DcMotorEx::class.java, name), never()).setPower(doubleThat { it != 0.0 })
            }
        }
    }

    @Test fun `a failed motor stop still stops the second wheel and restores the hub cache`() {
        val hub = mock(LynxModule::class.java)
        `when`(hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.MANUAL)
        val (op, _) = diagnostic(true, hub)
        val first = op.hardwareMap.get(DcMotorEx::class.java, "shooter1")
        val second = op.hardwareMap.get(DcMotorEx::class.java, "shooter2")
        op.init()
        verify(hub).bulkCachingMode = LynxModule.BulkCachingMode.OFF
        op.init_loop()
        op.gamepad2.y = true
        op.init_loop()
        op.start()
        op.gamepad1.b = true
        op.loop()
        verify(first).power = 0.25
        verify(second).power = 0.25
        clearInvocations(first, second)
        val disconnected = IllegalStateException("shooter1 disconnected")
        doThrow(disconnected).`when`(first).power = 0.0
        assertSame(disconnected, assertThrows(IllegalStateException::class.java) { op.stop() })
        verify(second).power = 0.0
        verify(hub).bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
    }

    @Test fun `partial diagnostic init restores caching and stops the acquired motor`() {
        val hub = mock(LynxModule::class.java)
        `when`(hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.AUTO)
        val (op, _) = diagnostic(true, hub)
        val first = op.hardwareMap.get(DcMotorEx::class.java, "shooter1")
        val missing = IllegalArgumentException("missing shooter2")
        `when`(op.hardwareMap.get(DcMotorEx::class.java, "shooter2")).thenThrow(missing)
        assertSame(missing, assertThrows(IllegalArgumentException::class.java) { op.init() })
        verify(first).power = 0.0
        verify(hub).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
        op.stop()
    }

    @Test fun `diagnostics cancel blocker updates on STOP`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic)
            op.init()
            verify(servo, never()).setPosition(anyDouble())
            op.init_loop()
            op.gamepad2.y = true
            op.init_loop()
            op.start()
            verify(servo).position = ShooterSubsystem.BLOCKER_CLOSED
            if (!motorDiagnostic) {
                op.gamepad1.b = true
                op.loop()
                verify(servo).position = 0.65
            }
            op.stop()
            op.loop()
            verify(servo).position = ShooterSubsystem.BLOCKER_CLOSED
        }
    }
}
