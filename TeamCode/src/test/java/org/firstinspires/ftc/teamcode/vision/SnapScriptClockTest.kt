package org.firstinspires.ftc.teamcode.vision

import org.junit.Assert.*
import org.junit.Test

class SnapScriptClockTest {
    @Test fun sdkPaddedRepliesAlignMonotonicClockAndExpire() {
        val bridge=SnapScriptBridge()
        val probe=bridge.syncProbe(1000.0)
        val reply=doubleArrayOf(-1.0,probe[2],probe[3],502.0,503.0,1.0,502.0,1.0).copyOf(32)
        assertTrue(bridge.accept(reply,1007.0))
        assertFalse(bridge.accept(reply,1008.0))
        val pose=doubleArrayOf(5.0,.2,.3,.4,90.0,0.0,-50.0,600.0).copyOf(32)
        assertTrue(bridge.accept(pose,1105.0))
        assertFalse(bridge.accept(pose,1106.0))
        val capture=bridge.captureTime(pose,40.0,1105.0,2.0)
        assertEquals(1061.0,capture[0],1e-9)
        assertTrue(capture[1]>=5)
        assertEquals(0,bridge.captureTime(pose,40.0,20000.0,2.0).size)
        assertTrue(bridge.accept(pose.copyOf().apply { this[7]=10.0 },1107.0))
        assertEquals(0,bridge.captureTime(pose,40.0,1107.0,2.0).size)
    }
}
