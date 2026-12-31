package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.junit.Test
import org.mockito.Mockito.*

class HoodDiagnosticTeleOpTest {
    private val servo = mock(ServoImplEx::class.java)
    private val op = HoodDiagnosticTeleOp().apply {
        hardwareMap = mock(HardwareMap::class.java)
        `when`(hardwareMap.tryGet(Servo::class.java, "hood")).thenReturn(servo)
        telemetry = mock(Telemetry::class.java)
        gamepad1 = Gamepad()
        init()
    }

    private fun tap(button: Gamepad.(Boolean) -> Unit) {
        op.gamepad1.button(true)
        op.loop()
        op.loop()
        op.gamepad1.button(false)
        op.loop()
    }

    @Test fun previewAndHeldStartDoNotMoveTheHood() {
        op.gamepad1.a = true
        op.start()
        tap { right_bumper = it }
        tap { dpad_right = it }
        verify(servo, never()).setPosition(anyDouble())
        op.gamepad1.a = false
        op.loop()
        tap { a = it }
        verify(servo).position = 0.66
        tap { dpad_left = it }
        verify(servo).position = 0.65
        tap { b = it }
        verify(servo, times(2)).setPwmDisable()
        tap { right_bumper = it }
        verify(servo, never()).position = 0.70
        tap { a = it }
        verify(servo).position = 0.70
        op.stop()
        verify(servo, times(3)).setPwmDisable()
        clearInvocations(servo)
        tap { right_bumper = it }
        verifyNoInteractions(servo)
    }

    @Test fun endpointsClampWithoutRepeatedWrites() {
        op.start()
        tap { a = it }
        repeat(12) { tap { right_bumper = it } }
        verify(servo).position = 0.82
        repeat(12) { tap { left_bumper = it } }
        verify(servo).position = 0.40
        verify(servo, times(15)).setPosition(anyDouble())
    }
}
