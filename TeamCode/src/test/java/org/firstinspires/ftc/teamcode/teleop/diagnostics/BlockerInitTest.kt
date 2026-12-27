package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.hardware.*
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.junit.Test
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.ArgumentMatchers.eq
import org.mockito.ArgumentMatchers.startsWith
import org.mockito.Mockito.*

class BlockerInitTest {
    private fun diagnostic(motorDiagnostic: Boolean, positions: BlockerPositions?): Pair<OpMode, Servo> {
        val map = mock(HardwareMap::class.java)
        val servo = mock(Servo::class.java)
        `when`(map.get(Servo::class.java, "blocker")).thenReturn(servo)
        `when`(map.getAll(LynxModule::class.java)).thenReturn(emptyList())
        for (name in listOf("shooter1", "shooter2"))
            `when`(map.get(DcMotorEx::class.java, name)).thenReturn(mock(DcMotorEx::class.java, RETURNS_DEEP_STUBS))
        val op: OpMode = if (motorDiagnostic) ShooterMotorDiagnosticTeleOp(positions) else BlockerDiagnosticTeleOp(positions)
        op.hardwareMap = map
        op.telemetry = mock(Telemetry::class.java)
        op.gamepad1 = Gamepad()
        return op to servo
    }

    @Test fun `diagnostics leave blocker untouched on INIT and STOP before Start`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic, BlockerPositions(closed = 0.24, open = 0.45))
            op.init()
            verify(servo, never()).setPosition(anyDouble())
            op.stop()
            verify(servo, never()).setPosition(anyDouble())
        }
    }

    @Test fun `diagnostics close blocker at Start and still close on normal STOP`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic, BlockerPositions(closed = 0.24, open = 0.45))
            op.init()
            verify(servo, never()).setPosition(anyDouble())
            op.start()
            verify(servo).position = 0.24
            if (!motorDiagnostic) {
                op.gamepad1.b = true
                op.loop()
                verify(servo).position = 0.45
            }
            op.stop()
            verify(servo, times(2)).position = 0.24
        }
    }

    @Test fun `diagnostics never move the blocker without confirmed positions and say why`() {
        for (motorDiagnostic in listOf(false, true)) {
            val (op, servo) = diagnostic(motorDiagnostic, null)
            op.init()
            op.start()
            op.gamepad1.a = true
            op.loop()
            op.gamepad1.a = false
            op.gamepad1.b = true
            op.loop()
            op.stop()
            verify(servo, never()).setPosition(anyDouble())
            verify(op.telemetry, times(2)).addData(eq("Blocker"), startsWith(BLOCKER_UNCONFIRMED))
        }
    }

    @Test fun `the Driver Station gets the confirmed positions`() {
        for (type in listOf(BlockerDiagnosticTeleOp::class.java, ShooterMotorDiagnosticTeleOp::class.java)) {
            val op = type.getConstructor().newInstance()
            val positions = type.getDeclaredField("positions").apply { isAccessible = true }.get(op)
            org.junit.Assert.assertSame(CONFIRMED_BLOCKER_POSITIONS, positions)
        }
    }
}
