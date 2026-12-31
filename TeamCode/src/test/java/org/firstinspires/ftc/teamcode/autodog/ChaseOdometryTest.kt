package org.firstinspires.ftc.teamcode.autodog

import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.pedro.PinpointHeadingLocalizer
import org.junit.Assert.assertEquals
import org.junit.Test

class ChaseOdometryTest {
    /** Stands in for the Pinpoint: heading is counterclockwise-positive, as measured on this robot. */
    private class RawSensor : Localizer {
        var raw = Pose(0.0, 0.0, 0.0)
        var updates = 0
        override fun update() { updates++ }
        override fun reset() { raw = Pose(0.0, 0.0, 0.0) }
        override fun setPose(pose: Pose) { raw = pose }
        override fun state(): MotionState = MotionState.zero().withPose(raw)
    }

    @Test fun `rejects faulted finite poses and nonfinite readings until recovery`() {
        val sensor = RawSensor()
        var ready = false
        val odometry = ChaseOdometry(sensor) { ready }
        assertEquals(null, odometry.readTracker())
        ready = true
        sensor.raw = Pose(Double.NaN, 0.0, 0.0)
        assertEquals(null, odometry.readTracker())
        sensor.reset()
        assertEquals(FieldFrame.HALF, odometry.readTracker()!!.x, 1e-9)
    }

    @Test
    fun `the start pose reads back and each read asks the sensor once`() {
        val sensor = RawSensor()
        val odometry = ChaseOdometry(PinpointHeadingLocalizer(sensor))
        odometry.setStart(12.0, -24.0, 0.5)
        val pose = odometry.read()!!
        assertEquals(12.0, pose.x(), 1e-9)
        assertEquals(-24.0, pose.y(), 1e-9)
        assertEquals(0.5, pose.heading(), 1e-9)
        assertEquals(1, sensor.updates)
    }

    @Test
    fun `a counterclockwise turn of the robot raises the heading the tracker gets`() {
        val sensor = RawSensor()
        val odometry = ChaseOdometry(PinpointHeadingLocalizer(sensor))
        // The raw Pinpoint heading rises when this robot turns counterclockwise.
        sensor.raw = Pose(0.0, 0.0, 0.3)
        assertEquals(0.3, odometry.read()!!.heading(), 1e-9)
    }

    @Test
    fun `standalone chase converts centered inches once and keeps the corrected yaw`() {
        val sensor = RawSensor().apply { raw = Pose(24.0, 12.0, 0.3) }
        val pose = ChaseOdometry(PinpointHeadingLocalizer(sensor)).readTracker()!!
        assertEquals(84 * FieldFrame.INCH, pose.x, 1e-9)
        assertEquals(48 * FieldFrame.INCH, pose.y, 1e-9)
        assertEquals(0.3, pose.theta, 1e-9)
        assertEquals(1, sensor.updates)
    }
}
