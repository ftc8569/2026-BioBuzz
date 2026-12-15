package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import com.pedropathing.ivy.CommandBuilder
import org.firstinspires.ftc.teamcode.Subsytem.IntakeSubsystem
import org.firstinspires.ftc.teamcode.Subsytem.ShooterSubsystem
import org.firstinspires.ftc.teamcode.Subsytem.ShooterSubsystem.ControlMode
import org.firstinspires.ftc.teamcode.autos.AutoShotTiming
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.teleop.BlockerFeedDelay
import org.firstinspires.ftc.teamcode.teleop.FeedControls

/** Hold position and perform right-bumper shooting, finishing after one second of transfer. */
class ShootCommand @JvmOverloads constructor(
    follower: Follower,
    shooter: ShooterSubsystem,
    intake: IntakeSubsystem,
    power: Double = ShooterSubsystem.DEFAULT_SHOOTER_PRESET,
    nanoTime: () -> Long = System::nanoTime,
    onTimeout: Runnable = Runnable {}
) : CommandBuilder() {
    init {
        require(power.isFinite() && power > 0.0 && power <= 1.0)
        var finished = false
        lateinit var shotTiming: AutoShotTiming
        var blockerDelay = BlockerFeedDelay(nanoTime)
        fun stopAll() {
            var failure = attemptCleanup(null, intake::forceStop)
            failure = attemptCleanup(failure, shooter::forceStop)
            failure = attemptCleanup(failure) { follower.stop() }
            failure?.let { throw it }
        }
        requiring(follower, shooter, intake)
        setStart {
            finished = false
            shotTiming = AutoShotTiming(1_000_000_000L, nanoTime())
            blockerDelay = BlockerFeedDelay(nanoTime)
            stopAll()
            shooter.startBlockerControl()
            shooter.setControlMode(ControlMode.VELOCITY_LQR)
            follower.hold(follower.pose())
        }
        setExecute {
            if (!finished) {
                shooter.updateShot(power, ControlMode.VELOCITY_LQR)
                val requested = FeedControls.intakePower(
                    stop = false, manualPower = 0.0, shooterPower = power,
                    preset = 1.0, mode = ControlMode.VELOCITY_LQR,
                    feedReady = shooter.feedReady, manualBlockerOpen = false
                )
                val transferPower = blockerDelay.apply(requested, shooter.blockerOpen)
                val result = shotTiming.update(nanoTime(), transferPower)
                finished = result != AutoShotTiming.Result.RUNNING
                if (finished) {
                    stopAll()
                    if (result == AutoShotTiming.Result.TIMED_OUT) onTimeout.run()
                } else {
                    intake.setPower(transferPower)
                }
            }
        }
        setDone { finished }
        setEnd { stopAll() }
    }
}
