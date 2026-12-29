package org.firstinspires.ftc.teamcode.bench

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.commands.AutoShotTiming
import org.firstinspires.ftc.teamcode.commands.BlockerFeedDelay
import org.firstinspires.ftc.teamcode.commands.FeedControls
import org.firstinspires.ftc.teamcode.commands.isNearPose
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import org.firstinspires.ftc.teamcode.teleop.controls.*
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.Vec3

internal fun controlBench(count: Int): Double {
    val launcher = LauncherGeometry(.09, -.08, .05)
    val gate = MatchFireGate()
    val controls = ShooterControls(initialRpm = 3240.0) // Frozen competition trace
    val assist = DriveIntakeControls()
    var time = 0L
    val delay = BlockerFeedDelay(true) { time }
    var total = 0.0
    repeat(count) { i ->
        val step = i % 80
        time = i * 15_000_000L
        controls.update(step in 62..68, step in 40..44, step == 60)
        assist.update(step == 17)
        val power = controls.requestedPower(step == 70, step in 5..55)
        val pose = RobotPose(.2 + i * .002, .5, .1 + step * .001)
        val target = if (step == 10) Vec3(pose.xMeters, .5, 1.5) else Vec3(1.7, .6, 1.5)
        val shot = solveMovingShot(target, pose, .08, -.02, .06, launcher,
            .05 + delay.remainingSeconds(), if (step < 60) 3.2 else null)
        val ready = gate.update(shot != null && step in 7..55 && step != 38, time / 1_000_000)
        val request = FeedControls.intakePower(step == 35, if (step == 76) -1.0 else .0, power,
            1.0, controls.mode, ready, step == 64, assist.minimumPower(step * .02))
        val intake = delay.apply(request, ready, waitForClose = true)
        delay.recordBlockerCommit(if (step == 18) null else ready)
        total += power + 2 * intake + (if (ready) 5 else 0) +
            (shot?.turretDegrees ?: -100.0) + (shot?.flightSeconds ?: 0.0) +
            (shot?.launchRelativeDistanceMeters ?: 0.0)
    }
    return total
}

/** A successful collection shot, then a second one with repeated failed alignment. */
internal fun autoBench(count: Int): Double {
    val goal = Pose(58.5, 12.0, -Math.PI / 2)
    var time = 0L
    var delay = BlockerFeedDelay { time }
    var shot = AutoShotTiming(1_000_000_000, time)
    var second = false
    var total = 0.0
    repeat(count) { i ->
        time = i * 40_000_000L
        val offset = if (second && i % 16 == 0) 2.2 else maxOf(.1, 3.5 - .2 * i)
        val actual = Pose(58.5 + offset, 12.0, -Math.PI / 2 + (i % 4) * .01)
        val aligned = isNearPose(actual, goal, 2.0, 3.0)
        val open = aligned && i > 13
        val power = FeedControls.intakePower(false, 0.0, .72, 1.0, ControlMode.VELOCITY_LQR, open, false)
        val feed = delay.apply(power, open)
        val result = shot.update(time, feed)
        total += feed + (if (aligned) 2 else 0) + result.ordinal * 4
        if (result != AutoShotTiming.Result.RUNNING) {
            second = true
            delay = BlockerFeedDelay { time }
            shot = AutoShotTiming(1_000_000_000, time)
        }
    }
    return total
}
