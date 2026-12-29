package org.firstinspires.ftc.teamcode.commands

import org.junit.Assert.assertEquals
import org.junit.Test

class BlockerFeedDelayTest {
    @Test fun `intermediate blocker positions do not start the opening or closing travel timer`() {
        var now = 0L
        val delay = BlockerFeedDelay(useCommittedState = true) { now }
        delay.recordBlockerCommit(null)
        now = 500_000_000
        assertEquals(0.0, delay.apply(1.0, true), 0.0)
        delay.recordBlockerCommit(true)
        assertEquals(0.0, delay.apply(1.0, true), 0.0)
        now += 200_000_000
        assertEquals(1.0, delay.apply(1.0, true), 0.0)
        delay.recordBlockerCommit(null)
        now += 500_000_000
        assertEquals(0.0, delay.apply(1.0, false, waitForClose = true), 0.0)
        delay.recordBlockerCommit(false)
        assertEquals(0.0, delay.apply(1.0, false, waitForClose = true), 0.0)
        now += 200_000_000
        assertEquals(1.0, delay.apply(1.0, false, waitForClose = true), 0.0)
    }

    @Test fun `automatic travel starts at successful blocker commit`() {
        var now = 0L
        val delay = BlockerFeedDelay(useCommittedState = true) { now }
        assertEquals(0.0, delay.apply(1.0, true, waitForClose = true), 0.0)
        now = 100_000_000L
        delay.recordBlockerCommit(true)
        now = 299_000_000L
        assertEquals(0.0, delay.apply(1.0, true, waitForClose = true), 0.0)
        now = 300_000_000L
        assertEquals(1.0, delay.apply(1.0, true, waitForClose = true), 0.0)
        assertEquals(0.0, delay.apply(1.0, false, waitForClose = true), 0.0)
        delay.recordBlockerCommit(false)
        now = 499_000_000L
        assertEquals(0.0, delay.apply(1.0, false, waitForClose = true), 0.0)
        now = 500_000_000L
        assertEquals(1.0, delay.apply(1.0, false, waitForClose = true), 0.0)
    }

    @Test fun `automatic collection waits for blocker to close after a shot`() {
        var now = 0L
        val delay = BlockerFeedDelay { now }
        delay.apply(0.0, true, waitForClose = true)
        now = 500_000_000L
        assertEquals(0.0, delay.remainingSeconds(), 0.0)
        assertEquals(0.0, delay.apply(1.0, false, waitForClose = true), 0.0)
        assertEquals(-1.0, delay.apply(-1.0, false, waitForClose = true), 0.0)
        now += 199_000_000
        assertEquals(0.0, delay.apply(1.0, false, waitForClose = true), 0.0)
        now += 1_000_000
        assertEquals(1.0, delay.apply(1.0, false, waitForClose = true), 0.0)
    }

    @Test fun `forward feed waits 200 milliseconds after opening without restarting each loop`() {
        var now = 0L
        val delay = BlockerFeedDelay { now }
        assertEquals(0.0, delay.apply(0.8, true), 0.0)
        now = 199_999_999L
        assertEquals(0.0, delay.apply(0.8, true), 0.0)
        now = 200_000_000L
        assertEquals(0.8, delay.apply(0.8, true), 0.0)
        now = 400_000_000L
        assertEquals(0.2, delay.apply(0.2, true), 0.0)
    }

    @Test fun `closing and reopening restarts delay but collection while closed is unchanged`() {
        var now = 0L
        val delay = BlockerFeedDelay { now }
        assertEquals(0.2, delay.apply(0.2, false), 0.0)
        delay.apply(0.8, true)
        now = 200_000_000L
        assertEquals(0.8, delay.apply(0.8, true), 0.0)
        assertEquals(0.2, delay.apply(0.2, false), 0.0)
        assertEquals(0.0, delay.apply(0.8, true), 0.0)
        now = 400_000_000L
        assertEquals(0.8, delay.apply(0.8, true), 0.0)
    }

    @Test fun `stop and reverse remain immediate and opening is tracked while stopped`() {
        var now = 0L
        val delay = BlockerFeedDelay { now }
        assertEquals(-0.6, delay.apply(-0.6, true), 0.0)
        now = 50_000_000L
        assertEquals(0.0, delay.apply(0.0, true), 0.0)
        assertEquals(0.0, delay.apply(0.8, true), 0.0)
        now = 200_000_000L
        assertEquals(0.8, delay.apply(0.8, true), 0.0)
    }
}
