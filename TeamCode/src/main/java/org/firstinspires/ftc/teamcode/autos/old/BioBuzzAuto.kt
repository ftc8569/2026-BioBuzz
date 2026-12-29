package org.firstinspires.ftc.teamcode.autos.old

import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import dev.nextftc.core.commands.Command
import dev.nextftc.core.commands.groups.SequentialGroup
import org.firstinspires.ftc.teamcode.autos.AutoShotTuning
import org.firstinspires.ftc.teamcode.autos.GuardedAuto
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand
import org.firstinspires.ftc.teamcode.commands.ShootCommand
import java.util.function.LongSupplier

/** A preload shot followed by one parking command or a camera-guided sequence. */
@Autonomous(name = "BasicRed Auto")
open class BioBuzzAuto(private val clock: LongSupplier = LongSupplier(System::nanoTime)) : GuardedAuto() {
    private lateinit var startPose: Pose
    private lateinit var path: Path
    private lateinit var shot: ShootCommand

    override fun initializeAuto() {
        phase = "INIT path construction"
        startPose = startingPose()
        path = buildPath(startPose)
        initializeFollower(startPose)
        initializeIntake()
        initializeShooter(clock)
        enableManualCaching()
        telemetry.setMsTransmissionInterval(50)
        phase = "INIT voltage polling"
        checkNotNull(shooter).startVoltagePolling()
        initializeExtras()
    }

    protected open fun initializeExtras() {}

    protected open fun afterShot(path: Path): Command {
        val drive = checkNotNull(follower)
        return FollowPathCommand(drive, path, { !drive.isBusy },
            beforeStart = { phase = "LOOP begin parking path" }, nanoTime = clock)
    }

    protected open fun startingPose(): Pose = PoseFactory.degrees().of(57.01798561151079, 9.221582733812928, 90.0)

    protected open fun buildPath(start: Pose): Path {
        // The original basic red export starts at 90 degrees and follows a constant 270 degrees.
        val end = PoseFactory.degrees().of(8.96906474820144, 97.8935251798561, 270.0)
        return Paths.line(start, end).constant(Math.toRadians(270.0))
    }

    protected open fun aimDegrees() = AutoShotTuning.basicRedDegrees

    override fun startAuto() {
        phase = "START blocker"
        val launcher = checkNotNull(shooter)
        launcher.startBlockerControl()
        shot = autoShot(clock, { telemetry.addData("Auto shot", "Aim or spin-up timed out. Continuing to park.") },
            ShootCommand.Profile.PRELOAD, aimDegrees(), startPose)
        phase = "START Pedro / Pinpoint"
        startRoutine(SequentialGroup(shot, afterShot(path)))
        telemetry.addData("Auto stage") { if (!routineRunning) "DONE" else if (shot.isDone) "DRIVING" else "INITIAL_SHOT" }
        telemetry.addData("LQR interval (ms)") { launcher.lqrIntervalMs }
        telemetry.addData("LQR frequency (Hz)") { launcher.lqrFrequencyHz }
        telemetry.addData("Shooter target RPM") { launcher.targetRpm }
        telemetry.addData("Flywheel 1 RPM") { launcher.measuredRpm1 }
        telemetry.addData("Flywheel 2 RPM") { launcher.measuredRpm2 }
        telemetry.addData("Feed latched") { launcher.feedReady }
        addPoseTelemetry()
    }

    override fun updateAuto() {
        updateFollower()
        phase = if (shot.isDone) "LOOP parking path" else "LOOP shooter / feed"
        if (updateRoutine()) stop()
    }
}

@Autonomous(name = "BasicBlue Auto")
class BasicBlueAuto(clock: LongSupplier = LongSupplier(System::nanoTime)) : BioBuzzAuto(clock) {
    override fun startingPose(): Pose = PoseFactory.degrees().of(83.07841726618705, 132.19424460431654, 90.0)
    override fun aimDegrees() = AutoShotTuning.basicBlueDegrees

    override fun buildPath(start: Pose): Path {
        val end = PoseFactory.degrees().of(132.9597122302158, 41.497122302158274, 90.0)
        return Paths.line(start, end).constant(Math.toRadians(90.0))
    }
}
