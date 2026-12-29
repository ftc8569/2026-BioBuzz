package org.firstinspires.ftc.teamcode.teleop.controls

import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.wrapAngle
import org.junit.Assert.*
import org.junit.Test

class FrameInputTest {
    @Test fun controlsAreStableDuringComputeAndClearOnTheNextSample() {
        val pad = Gamepad().apply { a = true; left_trigger = 0.5f; dpad_right = true; back = true }
        val frame = ControlSnapshot()
        frame.capture(pad)
        pad.a = false
        pad.left_trigger = 0f
        assertEquals(ControlSnapshot(a = true, left_trigger = 0.5f, dpad_right = true, back = true), frame)
        frame.capture(Gamepad())
        assertEquals(ControlSnapshot(), frame)
    }

    @Test fun unboundedHeadingsDoNotRequireOneIterationPerTurn() {
        assertEquals(0.5, wrapAngle(0.5), 0.0)
        assertEquals(-0.25, wrapAngle(20 * Math.PI - 0.25), 1e-12)
        assertTrue(wrapAngle(Double.MAX_VALUE) in -Math.PI..Math.PI)
        assertTrue(wrapAngle(Double.POSITIVE_INFINITY).isNaN())
    }
}
