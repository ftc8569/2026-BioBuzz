package org.firstinspires.ftc.teamcode.teleop.vision

import org.firstinspires.ftc.teamcode.wrapAngle
import com.pedropathing.controllers.Controller
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.follower.Follower
import com.pedropathing.follower.ManualDrive
import kotlin.math.abs

/** Pedro owns heading calculation only. Driver translation remains robot-centric. */
internal class PedroHiveHeadingLock(private val follower: Follower) {
    private val controller = Controller.proportional {
        HiveAimTuning.headingGain.takeIf { it.isFinite() && it >= 0 } ?: 0.0
    }

    fun calculate(forward: Double, strafeRight: Double, heading: Double): DrivePowers {
        val translation = DrivePowers(forward, -strafeRight, 0.0)
        val locked = ManualDrive.headingLock(follower, controller, translation, heading)
        val limit = HiveAimTuning.maxTurnPower.takeIf(Double::isFinite)?.coerceIn(0.0, .5) ?: 0.0
        val tolerance = HiveAimTuning.headingToleranceDegrees.takeIf(Double::isFinite)?.coerceIn(0.0, 10.0) ?: 2.0
        val error = wrapAngle(heading - follower.pose().heading())
        val turn = when {
            abs(error) <= Math.toRadians(tolerance) -> 0.0
            !locked.turn().isFinite() -> 0.0
            else -> locked.turn().coerceIn(-limit, limit)
        }
        return DrivePowers(locked.forward(), locked.strafe(), turn)
    }
}
