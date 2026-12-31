package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import dev.nextftc.core.commands.Command
import dev.nextftc.core.commands.groups.SequentialGroup
import dev.nextftc.core.commands.utility.NullCommand
import org.firstinspires.ftc.teamcode.commands.DeadlineCommand
import org.firstinspires.ftc.teamcode.commands.DriveLegCommand
import org.firstinspires.ftc.teamcode.commands.PressPickupCommand
import org.firstinspires.ftc.teamcode.commands.ShootCommand
import org.firstinspires.ftc.teamcode.commands.isNearPose
import org.firstinspires.ftc.teamcode.hardware.FlowerDescorer
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.teleop.controls.HoodControl
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import java.util.function.LongSupplier
import kotlin.math.hypot

/**
 * Backups for a match day without the auto dog: set paths, with the turret on the HIVE all the way. Both launch the 4 preloads for the
 * first TIP, then carry two loads of 4 POLLEN to the raised CELL from the rear wall for the second:
 *
 * - A, [First.GARDEN]: the garden, then the rear FLOWER. The FLOWER on the alliance wall is the spare load.
 * - B, [First.RED_FLOWER]: the FLOWER on the alliance wall, then the rear FLOWER. The garden is the spare load.
 *
 * The second TIP needs all 8, and is worth more than PARK: the second load may be launched to the end of
 * AUTO. The spare load makes up for lost balls, and is fetched only if there is time to launch it and park.
 * Nothing here has run on a robot: see docs/simulation.md, "Backup tip autos".
 */
abstract class TipAuto(private val blue: Boolean, private val first: First, private val nanoTime: LongSupplier) :
    GuardedAuto() {
    enum class First { GARDEN, RED_FLOWER }

    private lateinit var routes: TipRoutes
    private lateinit var pollen: PollenSensors
    private var descorer: FlowerDescorer? = null
    private var hood: HoodControl? = null
    private var camera: SnapScriptVision? = null
    private lateinit var tracker: HiveTracker
    private var feeding = false
    private var shotStarted = 0L
    private var startedNanos = 0L
    private var emptySince = 0L
    private var step = "waiting"
    private var shots = 0
    private val shooterPower get() = TipAutoTuning.shooterRpm / ShooterSubsystem.MAX_MOTOR_RPM

    /** The Limelight, if there is one. The simulator puts its own here. */
    internal open fun openCamera(): SnapScriptVision? = hardwareMap.tryGet(Limelight3A::class.java, "limelight")?.let(::SnapScriptVision)
    internal open fun visionMillis(): Double = SnapScriptBridge.monotonicMillis()

    override fun initializeAuto() {
        routes = TipRoutes(blue)
        initializeShooter(nanoTime)
        // Autos leave the trim off by default. It lets the flywheels reach the 1% window when kV is a little off.
        checkNotNull(shooter).trimGain = MatchTeleOpTuning.flywheelTrimGain
        checkNotNull(shooter).useTeleOpSpeedTolerance()
        phase = "INIT hood"
        hood = HoodControl.find(hardwareMap)
        phase = "INIT HIVE camera"
        if (TipAutoTuning.cameraCorrectionDegrees > 0.0) camera = openCamera()?.also { it.start() }
        tracker = HiveTracker(TurretHardware.find(hardwareMap), blue,
            camera?.let { TeleOpVision(it, HiveTracker.color(blue), ::visionMillis) }, { nanoTime.asLong / 1_000_000 }, ::visionMillis)
        initializeIntake()
        phase = "INIT storage beams and descorer"
        pollen = PollenSensors(hardwareMap, MatchTeleOpTuning.useFourthBeam)
        descorer = FlowerDescorer.find(hardwareMap, nanoTime::getAsLong)
        initializeFollower(routes.start, TipAutoTuning.driveSpeed)
        checkNotNull(follower).holdEnd.set(true)
        enableManualCaching()
        phase = "INIT voltage polling"
        checkNotNull(shooter).startVoltagePolling()
    }

    // What would keep the robot from shooting has to be seen before START.
    override fun updateInit() {
        val problem = tracker.problem ?: if (checkNotNull(shooter).blockerReferenced) null else "blocker not confirmed, press G2 Y"
        telemetry.addData("Shooting", (if (problem == null) "ready" else "WILL NOT SHOOT: $problem") as Any)
        telemetry.addData("Start", "back flat on the audience wall, intake toward the HIVE, turret facing the intake")
        telemetry.addData("Hood", if (hood != null) "found" else "MISSING: shots go wherever it stands")
        telemetry.addData("HIVE camera", if (camera != null) "found" else "none: aiming by pose only")
        telemetry.addData("Storage beams", if (pollen.installed) "found" else "missing: every feed takes its full time")
        telemetry.addData("Flower descorer", if (descorer != null) "found: the bar must be UP now" else "MISSING: flowerLeft, flowerRight")
    }

    override fun startAuto() {
        phase = "START blocker"
        checkNotNull(shooter).startBlockerControl()
        phase = "START hood"
        hood?.hold(TipAutoTuning.hoodPosition)
        phase = "START descorer"
        descorer?.startRetracted()
        phase = "START tip routine"
        startedNanos = nanoTime.asLong
        emptySince = startedNanos
        val endS = TipAutoTuning.endS
        val feedS = TipAutoTuning.feedS
        val garden = First.GARDEN
        val load = if (first == garden) arrayOf(leg("to the garden", 3.5, intakeWithin = 200.0, path = routes::garden), pickup(flower = false))
            else arrayOf(leg("to the alliance-wall flower", 4.0, path = routes::redFlower), pickup())
        val spare = if (first == garden) arrayOf(leg("back for the alliance-wall flower", 5.0, path = routes::redFlowerFromRear), pickup())
            else arrayOf(leg("back to the garden", 5.5, intakeWithin = 30.0, path = routes::gardenFromRear), pickup(flower = false))
        telemetry.addData("Step") { step }
        telemetry.addData("Launches") { shots }
        telemetry.addData("Turret") { tracker.status }
        telemetry.addData("Turret (deg)") { tracker.commandedDegrees }
        telemetry.addData("Time (s)") { "%.1f".format(elapsedS()) }
        addPoseTelemetry()
        startRoutine(SequentialGroup(
            // Everything but the park is cut at endS, whatever holds the robot up.
            DeadlineCommand(SequentialGroup(
                shoot(routes.start), NullCommand(),
                *load,
                leg("to the rear launch spot", 6.0, preSpin = true, path = if (first == garden) routes::gardenToRear else routes::redFlowerToRear),
                shoot(routes.rearLaunch), NullCommand(),
                // Worth starting while at least part of the feed still fits.
                DeadlineCommand(SequentialGroup(
                    leg("to the rear flower", 3.0, path = routes::rearFlower), pickup(),
                    leg("back to the launch spot", 3.0, preSpin = true, path = routes::backToLaunch),
                    shoot(routes.rearLaunch), NullCommand()),
                    remainingS = { endS - elapsedS() },
                    wanted = { atRear() && endS - elapsedS() >= REAR_TRIP_S + feedS / 4 }),
                DeadlineCommand(SequentialGroup(
                    *spare,
                    leg("to the rear launch spot", 6.0, preSpin = true, path = if (first == garden) routes::redFlowerToRear else routes::gardenToRear),
                    shoot(routes.rearLaunch), NullCommand()),
                    remainingS = { endS - TipAutoTuning.parkReserveS - elapsedS() },
                    wanted = { atRear() && endS - TipAutoTuning.parkReserveS - elapsedS() >= SPARE_TRIP_S }),
            ), remainingS = { endS - elapsedS() }),
            // Also takes the robot off the wall (LEAVE) when there is no time left to get all the way.
            DeadlineCommand(leg("to the parking spot", 6.0, path = routes::park), remainingS = { endS - elapsedS() })))
    }

    private fun atRear() = isNearPose(checkNotNull(follower).pose(), routes.rearLaunch, 6.0, 15.0)

    private fun shoot(from: Pose): Command = DeadlineCommand(
        ShootCommand(checkNotNull(follower), checkNotNull(shooter), checkNotNull(intake), shooterPower, nanoTime::getAsLong,
            onTimeout = { telemetry.addData("Auto shot", "Aim or spin-up timed out. Continuing the route.") },
            aimReady = ::aimed,
            transferNanos = { (TipAutoTuning.feedS * 1e9).toLong() },
            feedDone = { pollen.installed && nanoTime.asLong - emptySince >= EMPTY_NANOS },
            holdAt = from,
            blockerOpenNanos = TipAutoTuning.blockerOpenMillis * 1_000_000),
        remainingS = { TipAutoTuning.endS - elapsedS() },
        // A robot that was held up on the way keeps its balls instead of launching them at nothing.
        wanted = {
            val there = isNearPose(checkNotNull(follower).pose(), from, 5.0, 15.0)
            feeding = false
            shotStarted = nanoTime.asLong
            checkNotNull(shooter).useTeleOpSpeedTolerance()
            if (there) {
                step = "launching"
                shots++
            } else checkNotNull(shooter).forceStop()
            there
        })

    /** Wider once it feeds: closing the blocker for a nudge would cost more than a second. */
    private fun aimed(): Boolean {
        val v = checkNotNull(follower).velocity()
        val ready = tracker.onTarget(if (feeding) 5.0 else 2.0) && (feeding || hypot(v.vx, v.vy) < 6.0)
        feeding = ready
        // A flywheel that settles a little off its speed may still score. Balls that stay in cannot.
        if (nanoTime.asLong - shotStarted > SPIN_UP_NANOS) checkNotNull(shooter).useTeleOpSpeedTolerance(extraRpm = 90.0)
        return ready
    }

    private fun pickup(flower: Boolean = true): Command = PressPickupCommand(checkNotNull(follower), checkNotNull(intake),
        if (flower) TipAutoTuning.pickupS else TipAutoTuning.gardenS, TipAutoTuning.pushPower, nanoTime::getAsLong,
        // Without the fourth beam only 3 can be counted, so the pickup takes its full time.
        full = { MatchTeleOpTuning.useFourthBeam && pollen.occupied == 4 },
        deploy = { if (flower) descorer?.request(it) })

    private fun leg(name: String, timeoutS: Double, intakeWithin: Double = 0.0, preSpin: Boolean = false,
                    path: (Pose) -> Path): Command =
        DriveLegCommand(checkNotNull(follower), timeoutS, nanoTime::getAsLong, checkNotNull(intake), checkNotNull(shooter),
            intakeWithinIn = intakeWithin,
            preSpinWithinIn = if (preSpin) TipAutoTuning.preSpinInches else 0.0,
            shooterPower = shooterPower,
            beforeStart = { step = name; phase = "LOOP $name" }, pathFrom = path)

    private fun elapsedS() = (nanoTime.asLong - startedNanos) / 1e9

    override fun updateAuto() {
        updateFollower()
        phase = "LOOP turret"
        // After the preloads the robot works from the other side, where the first TIP raised the other CELL.
        val y = checkNotNull(follower).pose().y()
        tracker.audienceSide = y < FIELD / 2
        tracker.update(checkNotNull(follower).pose())
        phase = "LOOP storage beams"
        val now = nanoTime.asLong
        pollen.sample(now / 1_000_000)
        if (!pollen.sampled || pollen.occupied > 0) emptySince = now
        phase = "LOOP tip routine"
        val finished = updateRoutine()
        descorer?.move()
        if (finished) stop()
    }

    override fun releaseAuto() {
        var failure = attemptCleanup(null) { descorer?.cancel() }
        failure = attemptCleanup(failure) { if (::tracker.isInitialized) tracker.stop() }
        failure = attemptCleanup(failure) { hood?.stop() }
        failure = attemptCleanup(failure) { camera?.stop() }
        failure?.let { throw it }
    }

    private companion object {
        const val FIELD = 141.5
        const val SPIN_UP_NANOS = 2_500_000_000L
        /** Both drives, the pickup and the end of the spin-up. */
        const val REAR_TRIP_S = 6.5
        /** The same for the spare load, with a quick feed. */
        const val SPARE_TRIP_S = 9.0
        /** No ball at any beam for this long: the last one has gone through the flywheels too. */
        const val EMPTY_NANOS = 500_000_000L
    }
}

@Autonomous(name = "Backup A RED: garden + rear flower", group = "Backup")
class RedGardenTipAuto @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    TipAuto(false, First.GARDEN, nanoTime)

@Autonomous(name = "Backup A BLUE: garden + rear flower", group = "Backup")
class BlueGardenTipAuto @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    TipAuto(true, First.GARDEN, nanoTime)

@Autonomous(name = "Backup B RED: two flowers", group = "Backup")
class RedFlowerTipAuto @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    TipAuto(false, First.RED_FLOWER, nanoTime)

@Autonomous(name = "Backup B BLUE: two flowers", group = "Backup")
class BlueFlowerTipAuto @JvmOverloads constructor(nanoTime: LongSupplier = LongSupplier(System::nanoTime)) :
    TipAuto(true, First.RED_FLOWER, nanoTime)
