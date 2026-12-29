package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import dev.nextftc.core.commands.Command
import dev.nextftc.core.commands.groups.SequentialGroup
import org.firstinspires.ftc.teamcode.autodog.AutoDogCamera
import org.firstinspires.ftc.teamcode.autodog.AutoDogPipeline
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.ChaseBudget
import org.firstinspires.ftc.teamcode.autodog.FieldFrame
import org.firstinspires.ftc.teamcode.autodog.PedroFrame
import org.firstinspires.ftc.teamcode.autodog.PedroDogEyes
import org.firstinspires.ftc.teamcode.commands.ChaseBallsCommand
import org.firstinspires.ftc.teamcode.commands.DriveToPoseCommand
import org.firstinspires.ftc.teamcode.commands.pathAroundFrame
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import java.util.function.DoubleSupplier
import java.util.function.LongSupplier

/**
 * A TEST routine, not a match routine: shoot the preload as the preload-park autos do, let the
 * auto dog chase balls on the own half of the FIELD, then drive a new path from wherever the
 * robot is to the close parking spot, around the HIVE frame's bars when the straight line meets one. It shows how a chase step sits between Pedro paths.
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

    // Called in START: the camera mount, the limits and the gains are read from AutoDogTuning then.
    override fun afterShot(path: Path): Command {
        val cam = checkNotNull(camera)
        val drive = checkNotNull(follower)
        val limits = AutoDogTuning.autoLimits(blue)
        startedNanos = nanoTime.asLong
        val look = PedroDogEyes({ drive.pose() }, AutoDogPipeline.fromTuning({ cam.processor.latest }, fieldSize = PedroFrame.FIELD_INCHES * FieldFrame.INCH), limits.area)
        eyes = look
        // The budget is worked out when the shot is over, from what is left of the 30 s.
        val budget = DoubleSupplier {
            ChaseBudget.forPeriod((nanoTime.asLong - startedNanos) / 1e9, AutoDogTuning.autoParkReserveS, limits.budgetS)
        }
        val dog = ChaseBallsCommand(drive, checkNotNull(intake), look, limits, nanoTime::getAsLong, budget)
        chase = dog
        telemetry.addData("Auto dog") { dogStatus() }
        telemetry.addData("Ball camera") { "${cam.status}; ${cam.lock.status}" }
        return SequentialGroup(
            dog,
            DriveToPoseCommand(
                drive, path.endPose(),
                pathTo = { from, to -> pathAroundFrame(from, to, AutoDogTuning.frameClearanceM / FieldFrame.INCH, PedroFrame.FIELD_INCHES) },
                beforeStart = { phase = "LOOP begin parking path" }, nanoTime = nanoTime))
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

@Autonomous(name = "Auto Dog TEST: red preload, chase, park", group = "AutoDog")
class RedAutoDogTest @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    AutoDogTestAuto(false, nanoTime)

@Autonomous(name = "Auto Dog TEST: blue preload, chase, park", group = "AutoDog")
class BlueAutoDogTest @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    AutoDogTestAuto(true, nanoTime)
