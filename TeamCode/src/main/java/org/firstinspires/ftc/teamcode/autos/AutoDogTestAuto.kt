package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import dev.nextftc.core.commands.Command
import dev.nextftc.core.commands.groups.SequentialGroup
import org.firstinspires.ftc.teamcode.autodog.AutoDogCamera
import org.firstinspires.ftc.teamcode.autodog.AutoDogPipeline
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.ChaseBudget
import org.firstinspires.ftc.teamcode.autodog.FlowerRoute
import org.firstinspires.ftc.teamcode.autodog.PedroDogEyes
import org.firstinspires.ftc.teamcode.commands.ChaseBallsCommand
import org.firstinspires.ftc.teamcode.commands.DeadlineCommand
import org.firstinspires.ftc.teamcode.commands.DriveToPoseCommand
import org.firstinspires.ftc.teamcode.commands.ShootCommand
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import java.util.function.DoubleSupplier
import java.util.function.LongSupplier

/**
 * A TEST routine, not a match routine: shoot the preload as the preload-park autos do, let the
 * auto dog chase balls on the own half of the FIELD, drive back to the starting pose and launch
 * them, then drive to the close parking spot. It shows how a chase step sits between Pedro paths.
 * The second shot is skipped when no ball was chased, and cut short when it is time to park.
 *
 * Nothing here has run on a robot. First run it with the wheels off the floor. See
 * docs/autodog.md, "In autonomous".
 */
abstract class AutoDogTestAuto(private val blue: Boolean, private val nanoTime: LongSupplier) :
    PreloadParkAuto(blue, Parking.CLOSE, nanoTime) {
    private var camera: AutoDogCamera? = null
    private var eyes: PedroDogEyes? = null
    private var chase: ChaseBallsCommand? = null
    private var startedNanos = 0L
    private var cameraClosed = false

    override fun initializeExtras() {
        phase = "INIT ball camera"
        camera = AutoDogCamera(hardwareMap)
    }

    // Shown before START, while a missing camera can still be fixed. The exposure settles and is held
    // here too, on the view from the starting pose, and not while the robot shoots.
    override fun updateInit() {
        val cam = camera ?: return
        cam.lock.update(nanoTime.asLong / 1e9)
        // "as Any": as text these would be taken for format strings, and an error may hold a percent sign.
        telemetry.addData("Ball camera", (if (cam.portal == null) "PROBLEM: ${cam.status}" else cam.status) as Any)
        telemetry.addData("Camera lock", cam.lock.status as Any)
        val seen = cam.processor.latest
        telemetry.addData("Balls in view", (if (seen == null) "no camera frame yet"
            else seen.blobs.groupingBy { it.color }.eachCount()) as Any)
    }

    // Called in START: the camera mount, the limits and the gains are read from AutoDogTuning then.
    override fun afterShot(path: Path): Command {
        val cam = checkNotNull(camera)
        val drive = checkNotNull(follower)
        val limits = AutoDogTuning.autoLimits(blue)
        val route = FlowerRoute(AutoDogTuning.autoFlowerClearanceM, limits.robotArea, AutoDogTuning.autoHiveClearanceM)
        val launchPose = startingPose()
        val parkReserveS = AutoDogTuning.autoParkReserveS
        val secondShot = AutoDogTuning.autoSecondShot
        val chaseReserveS = parkReserveS + if (secondShot) AutoDogTuning.autoScoreReserveS else 0.0
        startedNanos = nanoTime.asLong
        val elapsedS = { (nanoTime.asLong - startedNanos) / 1e9 }
        val look = PedroDogEyes({ drive.pose() }, AutoDogPipeline.fromTuning({ cam.processor.latest }), limits.area, route)
        eyes = look
        // The budget is worked out when the shot is over, from what is left of the 30 s.
        val budget = DoubleSupplier {
            ChaseBudget.forPeriod(elapsedS(), chaseReserveS, limits.budgetS)
        }
        val dog = ChaseBallsCommand(drive, checkNotNull(intake), look, limits, nanoTime::getAsLong, budget)
        chase = dog
        val launch = DeadlineCommand(
            SequentialGroup(
                DriveToPoseCommand(drive, launchPose, pathTo = route::path,
                    beforeStart = { phase = "LOOP begin path back to launch" }),
                ShootCommand(drive, checkNotNull(shooter), checkNotNull(intake), nanoTime = nanoTime::getAsLong)),
            remainingS = { AUTO_SECONDS - parkReserveS - elapsedS() },
            wanted = { secondShot && dog.chased })
        telemetry.addData("Auto dog") { dogStatus() }
        telemetry.addData("Second shot") { launch.outcome.label }
        telemetry.addData("Ball camera") { "${cam.status}; ${cam.lock.status}" }
        return SequentialGroup(
            dog,
            launch,
            DriveToPoseCommand(drive, path.endPose(), pathTo = route::path, beforeStart = { phase = "LOOP begin parking path" }))
    }

    override fun updateAuto() {
        val now = nanoTime.asLong / 1e9
        camera?.lock?.update(now)
        // Before the chase starts, keep the ball map filled, so that the chase has its first ball at once.
        // The pose is the one of the last loop: good enough to watch with.
        if (chase?.active != true) eyes?.look(now)
        super.updateAuto()
    }

    override fun releaseAuto() {
        if (cameraClosed) return
        attemptCleanup(null) { camera?.close() }?.let { throw it }
        cameraClosed = true
    }

    private companion object {
        const val AUTO_SECONDS = 30.0
    }

    private fun dogStatus(): String {
        val dog = chase ?: return "not started"
        val aim = eyes?.dog?.aim
        return when {
            dog.active && aim != null -> "chasing %s at %.2f, %.2f m; %d collected".format(
                aim.color ?: '?', aim.x, aim.y, dog.collected)
            dog.active -> "looking; %d collected".format(dog.collected)
            dog.isDone -> "done: %s; %d collected".format(dog.why.label, dog.collected)
            else -> "waiting for the shot"
        }
    }
}

@Autonomous(name = "Auto Dog TEST: red preload, chase, shoot, park", group = "AutoDog")
class RedAutoDogTest @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    AutoDogTestAuto(false, nanoTime)

@Autonomous(name = "Auto Dog TEST: blue preload, chase, shoot, park", group = "AutoDog")
class BlueAutoDogTest @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    AutoDogTestAuto(true, nanoTime)
