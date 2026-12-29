package org.firstinspires.ftc.teamcode.vision

import org.junit.Assert.*
import org.junit.Test

class SnapInputSchedulerTest {
    @Test fun timeoutRecoversEvenWhenOutputIsFrozen() {
        val clock=SnapScriptBridge(); val scheduler=SnapInputScheduler(clock)
        val writes=mutableListOf<DoubleArray>()
        val normal=DoubleArray(13).apply { this[0]=1.0 }
        val frozen=doubleArrayOf(-1.0,999.0,0.0,10.0,11.0,1.0,1.0,1.0)
        val send:(DoubleArray)->Boolean={ writes.add(it);true }
        scheduler.update(frozen,0.0,{ normal },send)
        assertEquals(1.0,writes.last()[1],0.0)
        scheduler.update(frozen,400.0,{ normal },send)
        assertEquals(0.0,writes.last()[1],0.0)
        assertFalse(scheduler.waiting)
    }

    @Test fun failedAcknowledgementIsRetriedWithoutReacceptingDuplicateReply() {
        val scheduler=SnapInputScheduler(SnapScriptBridge())
        val normal=DoubleArray(13).apply { this[0]=1.0 }
        var probe=DoubleArray(0)
        scheduler.update(DoubleArray(8),1000.0,{ normal }) { probe=it;true }
        val reply=doubleArrayOf(-1.0,probe[2],probe[3],502.0,503.0,1.0,1.0,1.0)
        scheduler.update(reply,1007.0,{ normal }) { false }
        assertTrue(scheduler.waiting)
        var ack=false
        scheduler.update(reply,1010.0,{ normal }) { ack=it[1]==0.0;true }
        assertTrue(ack)
        assertFalse(scheduler.waiting)
    }

    @Test fun buildsNormalInputOnlyWhenWritingIt() {
        val scheduler = SnapInputScheduler(SnapScriptBridge())
        val output = DoubleArray(8)
        var built = 0
        val normal = { built++; DoubleArray(13) }
        scheduler.update(output, 0.0, normal) { true }
        scheduler.update(output, 100.0, normal) { error("Unexpected write") }
        assertEquals(0, built)
        scheduler.update(output, 350.0, normal) { true }
        assertEquals(1, built)
    }
}
