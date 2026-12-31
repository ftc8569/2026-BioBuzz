package org.firstinspires.ftc.teamcode.pedro

import org.firstinspires.ftc.teamcode.wrapAngle
import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity

/** With both channels reversed, Pinpoint +X is right and +Y is forward. Both frames are CCW. */
class PinpointHeadingLocalizer @JvmOverloads constructor(
    private val sensor: Localizer, private val checkSample: Runnable = Runnable {}
) : Localizer {
    override fun update() {
        sensor.update()
        checkSample.run()
    }

    override fun reset() = sensor.reset()
    override fun setPose(pose: Pose) = sensor.setPose(Pose(-pose.y(), pose.x(), toSensorHeading(pose.heading())))

    override fun state(): MotionState {
        val sample = sensor.state()
        val p = sample.pose()
        val v = sample.velocity()
        return MotionState.ofVelocity(
            Pose(p.y(), -p.x(), toRobotHeading(p.heading())),
            Velocity(v.vy, -v.vx, v.omega * Constants.PINPOINT_HEADING_DIRECTION)
        )
    }

    companion object {
        @JvmStatic fun toRobotHeading(yaw: Double) = wrapAngle(yaw * Constants.PINPOINT_HEADING_DIRECTION)
        @JvmStatic fun toSensorHeading(yaw: Double) = wrapAngle(yaw / Constants.PINPOINT_HEADING_DIRECTION)
    }
}
