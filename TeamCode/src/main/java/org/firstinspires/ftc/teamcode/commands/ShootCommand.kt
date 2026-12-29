package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import org.firstinspires.ftc.teamcode.commands.AutoShotTiming.Result
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import java.util.function.BooleanSupplier

/** Spin up, wait for the blocker, and run a timed transfer. */
class ShootCommand @JvmOverloads constructor(
    private val follower: Follower,
    private val shooter: ShooterSubsystem,
    private val intake: IntakeSubsystem,
    private val power: Double = ShooterSubsystem.DEFAULT_SHOOTER_PRESET,
    private val nanoTime: () -> Long = System::nanoTime,
    private val onTimeout: Runnable = Runnable {},
    private val profile: Profile = Profile.COLLECTION,
    private val aimReady: BooleanSupplier = BooleanSupplier { false },
    private val stopAim: Runnable = Runnable {}
) : Command() {
    enum class Profile(val transferNanos: Long, val holdPose: Boolean) {
        COLLECTION(1_000_000_000L, true),
        PRELOAD(2_000_000_000L, false)
    }

    private var result = Result.RUNNING
    private lateinit var shotTiming: AutoShotTiming
    private lateinit var blockerDelay: BlockerFeedDelay
    override val isDone: Boolean get() = result != Result.RUNNING

    init {
        require(power.isFinite() && power > 0.0 && power <= 1.0)
        requires(follower, shooter, intake)
    }

    override fun start() {
        result = Result.RUNNING
        shotTiming = AutoShotTiming(profile.transferNanos, nanoTime())
        blockerDelay = BlockerFeedDelay(nanoTime = nanoTime)
        if (profile.holdPose) stopAll()
        shooter.permitBlocker(false)
        shooter.startBlockerControl()
        if (profile.holdPose) {
            shooter.setControlMode(ControlMode.VELOCITY_LQR)
            follower.hold(follower.pose())
        } else {
            follower.stop()
        }
    }

    override fun update() {
        if (isDone) return
        val aligned = aimReady.asBoolean
        shooter.permitBlocker(aligned)
        shooter.updateShot(power, ControlMode.VELOCITY_LQR)
        val requested = FeedControls.intakePower(
            stop = false, manualPower = 0.0, shooterPower = power,
            preset = if (profile == Profile.COLLECTION) 1.0 else power, mode = ControlMode.VELOCITY_LQR,
            feedReady = aligned && shooter.feedReady, manualBlockerOpen = false
        )
        val open = aligned && shooter.blockerOpen && shooter.blockerOpenIssued
        val transferPower = blockerDelay.apply(if (open) requested else 0.0, open)
        result = shotTiming.update(nanoTime(), transferPower)
        if (isDone) {
            stopAll()
            if (result == Result.TIMED_OUT) onTimeout.run()
        } else {
            intake.setPower(transferPower)
        }
    }

    override fun stop(interrupted: Boolean) {
        if (interrupted) stopAll()
    }

    private fun stopAll() {
        var failure = attemptCleanup(null, intake::forceStop)
        failure = attemptCleanup(failure, shooter::forceStop)
        failure = attemptCleanup(failure, stopAim::run)
        if (profile.holdPose) failure = attemptCleanup(failure) { follower.stop() }
        failure?.let { throw it }
    }
}
