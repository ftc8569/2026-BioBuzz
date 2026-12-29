package org.firstinspires.ftc.teamcode.teleop.controls

import org.junit.Assert.*
import org.junit.Test

class FeedPulseTest {
    @Test fun pulseStartsAtCommitAndRequiresAnotherCloseAndReading() {
        val pulse = FeedPulse()
        fun update(time: Long, detected: Boolean = true, closed: Boolean = true) =
            pulse.update(time, ready = true, detected, closed, 0.05)

        assertFalse(update(0))
        assertTrue(update(100))
        assertTrue(update(450, closed = false))
        pulse.rollerCommitted(1.0, 450)
        assertTrue(update(499, detected = false, closed = false))
        assertFalse(update(500, closed = false))
        assertFalse(update(620, closed = false))
        assertFalse(update(650, detected = false))
        assertFalse(update(751))
        assertTrue(update(851))
    }

    @Test fun sustainedGapClosesGateEvenIfNoRollerCommitArrives() {
        val pulse = FeedPulse()
        pulse.update(0, true, true, true, 0.1)
        assertTrue(pulse.update(100, true, true, true, 0.1))
        assertTrue(pulse.update(400, true, false, false, 0.1))
        assertFalse(pulse.update(401, true, false, false, 0.1))
        assertFalse(pulse.update(402, true, true, false, 0.1))
    }

    @Test fun invalidReleaseAndClockResetCannotExtendAFeed() {
        val pulse = FeedPulse()
        pulse.update(0, true, true, true, 0.1)
        assertFalse(pulse.update(100, true, true, true, Double.NaN))
        assertFalse(pulse.update(101, true, true, true, 0.1))
        assertTrue(pulse.update(201, true, true, true, 0.1))
        pulse.rollerCommitted(1.0, 201)
        assertFalse(pulse.update(180, true, true, false, 0.1))
    }
}
