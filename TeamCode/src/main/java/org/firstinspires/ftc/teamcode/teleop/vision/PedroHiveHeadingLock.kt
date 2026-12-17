package org.firstinspires.ftc.teamcode.teleop.vision

import com.pedropathing.controllers.Controller
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.follower.Follower
import com.pedropathing.follower.ManualDrive
import kotlin.math.abs

/** Pedro computes heading only; existing robot-centric translation/output ownership is preserved. */
internal class PedroHiveHeadingLock(private val follower: Follower) {
    private val controller=Controller.proportional { HiveAimTuning.headingGain.takeIf { it.isFinite() && it>=0 } ?: 0.0 }
    fun calculate(forward: Double, strafeRight: Double, heading: Double): DrivePowers {
        val locked=ManualDrive.headingLock(follower,controller,DrivePowers(forward,-strafeRight,0.0),heading)
        val limit=HiveAimTuning.maxTurnPower.takeIf { it.isFinite() }?.coerceIn(0.0,.5) ?: 0.0
        val error=kotlin.math.atan2(kotlin.math.sin(heading-follower.pose().heading()),kotlin.math.cos(heading-follower.pose().heading()))
        val tolerance=HiveAimTuning.headingToleranceDegrees.takeIf { it.isFinite() }?.coerceIn(0.0,10.0) ?: 2.0
        val turn=if(abs(error)<=Math.toRadians(tolerance)) 0.0 else locked.turn().takeIf { it.isFinite() }?.coerceIn(-limit,limit) ?: 0.0
        return DrivePowers(locked.forward(),locked.strafe(),turn)
    }
}
