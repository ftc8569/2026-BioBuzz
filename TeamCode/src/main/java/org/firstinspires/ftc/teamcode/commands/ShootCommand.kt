package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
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
    private val stopAim: Runnable = Runnable {},
    /** The longest feed, asked when the shot starts. */
    private val transferNanos: () -> Long = { profile.transferNanos },
    /** Ends the feed early, for instance when the storage beams see no more balls. Asked only while feeding. */
    private val feedDone: BooleanSupplier = BooleanSupplier { false },
    /** Where to hold while shooting. null: wherever the robot is when the shot starts. */
    private val holdAt: Pose? = null,
    /** From the open command to the first feed. TeleOp waits 700 ms for the blocker's full stroke. */
    private val blockerOpenNanos: Long = 200_000_000L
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
        shotTiming = AutoShotTiming(transferNanos(), nanoTime())
        blockerDelay = BlockerFeedDelay(openTravelNanos = blockerOpenNanos, nanoTime = nanoTime)
        if (profile.holdPose) stopAll()
        shooter.permitBlocker(false)
        shooter.startBlockerControl()
        if (profile.holdPose) {
            shooter.setControlMode(ControlMode.VELOCITY_LQR)
            follower.hold(holdAt ?: follower.pose())
        } else {
            follower.stop()
        }
    }

    override fun update() {
        if (isDone) return
        val aligned = aimReady.asBoolean
        shooter.permitBlocker(aligned)
        shooter.updateShot(power, ControlMode.VELOCITY_LQR)
        // Non-phased outputs are committed by updateShot. Only a confirmed open write starts travel.
        val open = aligned && shooter.blockerOpen && shooter.blockerOpenIssued
        val feedPower = if (profile == Profile.COLLECTION) 1.0 else power
        val transferPower = blockerDelay.apply(if (open && shooter.feedReady) feedPower else 0.0, open)
        result = shotTiming.update(nanoTime(), transferPower)
        if (result == Result.RUNNING && transferPower > 0.0 && feedDone.asBoolean) result = Result.COMPLETE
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
