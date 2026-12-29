package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.hardware.*
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.junit.Test
import org.junit.Assert.assertEquals
import org.mockito.ArgumentCaptor
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*

class BlockerInitTest {
    private fun diagnostic(motorDiagnostic: Boolean): Pair<OpMode, ServoImplEx> {
        val map = mock(HardwareMap::class.java)
        val servo = mock(ServoImplEx::class.java)
        `when`(map.get(Servo::class.java, "blocker")).thenReturn(servo)
        `when`(map.getAll(LynxModule::class.java)).thenReturn(emptyList())
        for (name in listOf("shooter1", "shooter2", "driveFL"))
            `when`(map.get(DcMotorEx::class.java, name)).thenReturn(mock(DcMotorEx::class.java))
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
            op.gamepad2.y = true
            op.init_loop()
            op.start()
            val calls = inOrder(servo)
            val range = ArgumentCaptor.forClass(PwmControl.PwmRange::class.java)
            calls.verify(servo).pwmRange = range.capture()
            assertEquals(500.0, range.value.usPulseLower, 0.0)
            assertEquals(2500.0, range.value.usPulseUpper, 0.0)
            calls.verify(servo).position = ShooterSubsystem.BLOCKER_CLOSED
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

    @Test fun `diagnostics cancel blocker updates on STOP`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic)
            op.init()
            verify(servo, never()).setPosition(anyDouble())
            op.gamepad2.y = true
            op.init_loop()
            op.start()
            verify(servo).position = ShooterSubsystem.BLOCKER_CLOSED
            if (!motorDiagnostic) {
                op.gamepad1.b = true
                op.loop()
                verify(servo).position = ShooterSubsystem.BLOCKER_OPEN
            }
            op.stop()
            op.loop()
            verify(servo).position = ShooterSubsystem.BLOCKER_CLOSED
        }
    }
}
