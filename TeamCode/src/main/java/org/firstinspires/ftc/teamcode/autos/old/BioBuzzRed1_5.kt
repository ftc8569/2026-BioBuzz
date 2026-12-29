package org.firstinspires.ftc.teamcode.autos.old

import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import dev.nextftc.core.commands.groups.SequentialGroup
import dev.nextftc.core.commands.utility.NullCommand
import org.firstinspires.ftc.teamcode.autos.AutoShotTuning
import org.firstinspires.ftc.teamcode.autos.CollectionRoute
import org.firstinspires.ftc.teamcode.autos.GuardedAuto
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand
import org.firstinspires.ftc.teamcode.commands.ShootCommand
import java.util.function.LongSupplier

@Autonomous(name = "BioBuzzRed1.5")
open class BioBuzzRed1_5(
    private val blue: Boolean = false,
    private val clock: LongSupplier = LongSupplier(System::nanoTime)
) : GuardedAuto() {
    private lateinit var route: CollectionRoute

    override fun initializeAuto() {
        initializeShooter(clock)
        initializeIntake()
        phase = "INIT path construction"
        route = CollectionRoute(blue)
        initializeFollower(route.start, 28.0)
        checkNotNull(follower).holdEnd.set(true)
        enableManualCaching()
        phase = "INIT voltage polling"
        checkNotNull(shooter).startVoltagePolling()
    }

    override fun startAuto() {
        phase = "START blocker"
        checkNotNull(shooter).startBlockerControl()
        phase = "START collection routine"
        val first = if (blue) AutoShotTuning.blueCollectionFirstDegrees else AutoShotTuning.redCollectionFirstDegrees
        val second = if (blue) AutoShotTuning.blueCollectionSecondDegrees else AutoShotTuning.redCollectionSecondDegrees
        // Pedro needs one update between releasing the shot hold and starting the next path.
        startRoutine(SequentialGroup(
            shoot(first, route.start), NullCommand(),
            follow(route.collect, 1.0), follow(route.returnToShot),
            shoot(second, route.second), NullCommand(), follow(route.park)
        ))
        val drive = checkNotNull(follower)
        telemetry.addData("Path state") { drive.mode() }
        telemetry.addData("X (in)") { drive.pose().x() }
        telemetry.addData("Y (in)") { drive.pose().y() }
        telemetry.addData("Heading (deg)") { Math.toDegrees(drive.pose().heading()) }
    }

    private fun shoot(angle: Double, pose: Pose) = autoShot(
        clock, { telemetry.addData("Auto shot", "Aim or spin-up timed out. Continuing the route.") },
        ShootCommand.Profile.COLLECTION, angle, pose
    )

    private fun follow(path: Path, power: Double = 0.0): FollowPathCommand {
        val drive = checkNotNull(follower)
        return FollowPathCommand(drive, path, { !drive.isBusy }, checkNotNull(intake), power,
            { phase = "LOOP begin collection route path" }, clock, requireEndpoint = true)
    }

    override fun updateAuto() {
        updateFollower()
        phase = "LOOP collection routine"
        if (updateRoutine()) stop()
    }
}

@Autonomous(name = "BioBuzz Auto Blue")
class BioBuzzAutoBlue(clock: LongSupplier = LongSupplier(System::nanoTime)) : BioBuzzRed1_5(true, clock)
