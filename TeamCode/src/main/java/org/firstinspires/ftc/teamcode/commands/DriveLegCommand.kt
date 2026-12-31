package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import kotlin.math.hypot

/**
 * One leg of a timed auto: a Pedro path built when the leg starts, from wherever the robot then is.
 * It ends once the robot is at the end and slow, without Pedro's own second of settling, or after
 * [timeoutS]: a robot held up by a wall, a FLOWER or another robot goes on with the routine. (FollowPathCommand
 * ends the whole auto then.) The next step has to check where the robot is.
 *
 * Near its end the leg can already do the next step's work: run the intake from [intakeWithinIn] of the
 * end, or bring the flywheels to speed from [preSpinWithinIn], with the blocker held closed.
 */
class DriveLegCommand(
    private val follower: Follower,
    private val timeoutS: Double,
    private val nanoTime: () -> Long,
    private val intake: IntakeSubsystem,
    private val shooter: ShooterSubsystem,
    private val intakeWithinIn: Double = 0.0,
    private val preSpinWithinIn: Double = 0.0,
    private val shooterPower: Double = ShooterSubsystem.DEFAULT_SHOOTER_PRESET,
    private val beforeStart: Runnable = Runnable {},
    private val pathFrom: (Pose) -> Path,
) : Command() {
    private var startedAt = 0L
    private var end = Pose(0.0, 0.0, 0.0)
    override var isDone = false
        private set

    init {
        requires(follower, intake, shooter)
    }

    override fun start() {
        beforeStart.run()
        isDone = false
        startedAt = nanoTime()
        val path = pathFrom(follower.pose())
        end = path.endPose()
        follower.follow(path)
        work()
    }

    override fun update() {
        if (isDone) return
        work()
        val v = follower.velocity()
        isDone = nanoTime() - startedAt >= timeoutS * 1e9 || !follower.isBusy ||
            (isNearPose(follower.pose(), end, ARRIVED_IN, ARRIVED_DEGREES) && hypot(v.vx, v.vy) < ARRIVED_SPEED)
    }

    private fun work() {
        val left = follower.pose().distance(end)
        intake.setPower(if (left < intakeWithinIn) 1.0 else 0.0)
        if (left < preSpinWithinIn) {
            shooter.permitBlocker(false)
            shooter.updateShot(shooterPower, ControlMode.VELOCITY_LQR)
        }
    }

    override fun stop(interrupted: Boolean) {
        var failure = attemptCleanup(null) { intake.setPower(0.0) }
        if (interrupted) failure = attemptCleanup(failure, shooter::forceStop)
        failure = attemptCleanup(failure, follower::stop)
        failure?.let { throw it }
    }

    private companion object {
        const val ARRIVED_IN = 1.2
        const val ARRIVED_DEGREES = 2.0
        const val ARRIVED_SPEED = 8.0
    }
}
