package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.Servo
import org.junit.Test
import org.mockito.Mockito.*

class PositionalServoTest {
    private var now = 0L
    private var delay = 150L
    private val servo = mock(Servo::class.java)
    private val positioner = PositionalServo(servo, { delay }) { now }

    @Test fun `a half range move uses two quarter steps separated by configured delay`() {
        positioner.confirmPosition(0.0)
        positioner.update(0.5)
        verify(servo).position = 0.25
        now = 149_000_000
        positioner.update(0.5)
        verifyNoMoreInteractions(servo)
        now += 1_000_000
        positioner.update(0.5)
        verify(servo).position = 0.5
    }

    @Test fun `late ticks issue one step and retarget from the last issued position`() {
        positioner.confirmPosition(0.0)
        positioner.update(1.0)
        now = 2_000_000_000
        positioner.update(1.0)
        positioner.update(1.0)
        verify(servo).position = 0.25
        verify(servo).position = 0.5
        verifyNoMoreInteractions(servo)
        delay = 300L
        now += 299_000_000
        positioner.update(0.1)
        verifyNoMoreInteractions(servo)
        now += 1_000_000
        positioner.update(0.1)
        verify(servo, times(2)).position = 0.25
        now += 300_000_000
        positioner.update(0.1)
        verify(servo).position = 0.1
    }

    @Test fun `unknown and canceled references never issue motion`() {
        positioner.update(1.0)
        verifyNoInteractions(servo)
        positioner.confirmPosition(0.0)
        positioner.update(1.0)
        verify(servo).position = 0.25
        positioner.cancel()
        now += 1_000_000_000
        positioner.update(1.0)
        verifyNoMoreInteractions(servo)
    }
}
