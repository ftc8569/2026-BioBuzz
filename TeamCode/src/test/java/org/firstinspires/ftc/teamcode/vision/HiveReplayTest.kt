package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.bench.hiveBench
import org.firstinspires.ftc.teamcode.bench.solverBench
import org.junit.Assert.*
import org.junit.Test

class HiveReplayTest {
    @Test fun bothReplaysResetAndMatchTheOriginalDesktopTraces() {
        repeat(2) {
            assertEquals(10438.967316269589, hiveBench(256), 1e-8)
            assertEquals(23.187999999999903, solverBench(8), 1e-8)
        }
    }

    @Test fun alternatingVisibleColorsDoNotLeakFitStateBetweenFrames() {
        val solver = HivePoseSolver()
        val pose = RobotPose(.42, -.31, Math.toRadians(28.0))
        val inverse = pose.asTransform().inverse()
        for (id in 30..45) {
            val red = HiveFieldModel.isRed(id)
            val tip = Math.toRadians(if (red) 49.0 else -35.0)
            val tag = TagObservation(id, inverse * HiveFieldModel.tagPose(id, tip)!!)
            val fit = solver.solve(listOf(tag.copy(id = 20), tag, tag.copy(id = 70)))!!
            assertEquals(1, fit.tagCount)
            assertEquals(pose.xMeters, fit.robot.xMeters, 1e-6)
            assertEquals(pose.yMeters, fit.robot.yMeters, 1e-6)
            assertEquals(pose.headingRadians, fit.robot.headingRadians, 1e-6)
            assertEquals(tip, (if (red) fit.redHiveAngleRadians else fit.blueHiveAngleRadians)!!, 1e-6)
            assertNull(if (red) fit.blueHiveAngleRadians else fit.redHiveAngleRadians)
        }
    }

    @Test fun clockRejectsMalformedRepliesAndKeepsTheBestRecentProbe() {
        val bridge = SnapScriptBridge()
        assertFalse(bridge.accept(null, 1.0))
        assertEquals(0, bridge.captureTime(null, 37.5, 1.0, 2.0).size)
        val probe = bridge.syncProbe(1000.25)
        val echo = doubleArrayOf(-1.0, probe[2], probe[3], 502.0, 503.0, 1.0, 502.0, 1.0)
        assertFalse(bridge.accept(echo, 2500.0))
        assertTrue(bridge.awaitingSync())
        assertTrue(bridge.accept(echo, 1007.25))
        assertFalse(bridge.awaitingSync())
        val uncertainty = bridge.uncertaintyMs(1010.0)
        val next = bridge.syncProbe(1500.0)
        val slowEcho = doubleArrayOf(-1.0, next[2], next[3], 1002.0, 1003.0, 1.0, 1002.0, 1.0)
        assertTrue(bridge.accept(slowEcho, 1901.0))
        assertEquals(uncertainty + 891.0 * 50e-6, bridge.uncertaintyMs(1901.0), 1e-10)
        val msg = bridge.orientationInput(23.0, 44.0, 68.0, 1900.0, 1901.0, 37.5, true)
        assertArrayEquals(doubleArrayOf(1.0, 0.0, 2.0, 1901.0, 23.0, 44.0, 68.0, 1900.0, 1.0,
            501.25, bridge.uncertaintyMs(1901.0), 1.0, 37.5), msg, 1e-10)
        assertEquals(0.0, bridge.orientationInput(0.0, 0.0, 0.0, 0.0, 12000.0, 37.5, false)[11], 0.0)
    }
    @Test fun workerKeepsOneCaptureUntilExpiryAndResumesAfterAFreshFrame() {
        val writes = mutableListOf<DoubleArray>()
        val reader = SnapScriptReader { writes.add(it) }
        reader.process(DoubleArray(8), 1000.0, 0L, 40.0, null)
        val probe = writes.single()
        val reply = doubleArrayOf(-1.0, probe[2], probe[3], 502.0, 503.0, 1.0, 502.0, 1.0)
        assertNull(reader.process(reply, 1007.0, 0L, 40.0, null))
        assertEquals(0.0, writes.last()[1], 0.0)
        val raw = doubleArrayOf(5.0, .2, .3, .4, 0.0, 0.0, -50.0, 600.0)
        val first = reader.process(raw, 1105.0, 0L, 40.0, null)!!
        assertNotNull(first.timedPose)
        assertEquals(1061.0, first.timedPose!!.captureMillis, 1e-9)
        assertNull(reader.process(raw, 1106.0, 0L, 40.0, null))
        assertSame(first, first.at(1355.0))
        assertNull(first.at(1356.0).timedPose)
        assertNull(reader.process(raw, 1356.0, 0L, 40.0, null)!!.packet)
        raw[7] = 860.0
        val gyro = FieldGyroSample(23.0, 44.0, 68.0, 1360.0)
        val next = reader.process(raw, 1365.0, 0L, Double.NaN, gyro)!!
        assertEquals(1323.38, next.timedPose!!.captureMillis, 1e-9)
        assertEquals(1.0, writes.last()[8], 0.0)
    }
}
