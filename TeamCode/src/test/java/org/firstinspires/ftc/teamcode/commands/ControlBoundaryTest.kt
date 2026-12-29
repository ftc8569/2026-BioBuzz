package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.math.Pose
import org.junit.Assert.*
import org.junit.Test

class ControlBoundaryTest {
    @Test fun badPowerCannotStartOrFinishTransfer() {
        val shot = AutoShotTiming(1_000_000_000L, 0L)
        assertEquals(AutoShotTiming.Result.RUNNING, shot.update(0, 1.0))
        assertEquals(AutoShotTiming.Result.RUNNING, shot.update(1_000_000_000L, Double.NaN))
        assertEquals(AutoShotTiming.Result.TIMED_OUT, shot.update(7_000_000_000L, Double.POSITIVE_INFINITY))
    }

    @Test fun poseGateIncludesBoundaryAndHandlesWrap() {
        val expected = Pose(0.0, 0.0, Math.toRadians(359.0))
        assertTrue(isNearPose(Pose(2.0, 0.0, Math.toRadians(1.0)), expected, 2.0, 3.0))
        assertFalse(isNearPose(Pose(2.0001, 0.0, Math.toRadians(1.0)), expected, 2.0, 3.0))
        assertFalse(isNearPose(Pose(0.0, 0.0, Math.toRadians(2.01)), expected, 2.0, 3.0))
        assertFalse(isNearPose(Pose(Double.NaN, 0.0, 0.0), expected, 2.0, 3.0))
    }
}
