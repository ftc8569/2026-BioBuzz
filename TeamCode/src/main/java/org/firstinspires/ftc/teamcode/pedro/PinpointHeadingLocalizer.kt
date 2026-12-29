package org.firstinspires.ftc.teamcode.pedro

import org.firstinspires.ftc.teamcode.wrapAngle
import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity

/** Normalize clockwise Pinpoint yaw once, at the sensor boundary. Translation is unchanged. */
class PinpointHeadingLocalizer @JvmOverloads constructor(
    private val sensor: Localizer, private val checkSample: Runnable = Runnable {}
) : Localizer {
    override fun update() {
        sensor.update()
        checkSample.run()
    }

    override fun reset() = sensor.reset()
    override fun setPose(pose: Pose) = sensor.setPose(Pose(pose.x(), pose.y(), toSensorHeading(pose.heading())))

    override fun state(): MotionState {
        val sample = sensor.state()
        val p = sample.pose()
        val v = sample.velocity()
        return MotionState.ofVelocity(
            Pose(p.x(), p.y(), toRobotHeading(p.heading())),
            Velocity(v.vx, v.vy, v.omega * Constants.PINPOINT_HEADING_DIRECTION)
        )
    }

    companion object {
        @JvmStatic fun toRobotHeading(yaw: Double) = wrapAngle(yaw * Constants.PINPOINT_HEADING_DIRECTION)
        @JvmStatic fun toSensorHeading(yaw: Double) = wrapAngle(yaw / Constants.PINPOINT_HEADING_DIRECTION)
    }
}
