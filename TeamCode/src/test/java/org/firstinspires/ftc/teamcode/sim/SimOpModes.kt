package org.firstinspires.ftc.teamcode.sim

import com.pedropathing.algorithm.Foresight
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.pedropathing.utils.Timer
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.util.RobotLog
import dev.nextftc.core.commands.CommandManager
import dev.nextftc.core.components.Component
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl
import org.firstinspires.ftc.teamcode.autodog.AutoDogCamera
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.BallVisionProcessor
import org.firstinspires.ftc.teamcode.autodog.CameraLock
import org.firstinspires.ftc.teamcode.autodog.PedroDogEyes
import org.firstinspires.ftc.teamcode.autos.AutoDogTestAuto
import org.firstinspires.ftc.teamcode.autos.GuardedAuto
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzBackupAuto
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.teleop.BioBuzzTeleOp
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.HiveVisionTuning
import org.mockito.MockedStatic
import org.mockito.Mockito.CALLS_REAL_METHODS
import org.mockito.Mockito.mock
import org.mockito.Mockito.mockConstruction
import org.mockito.Mockito.mockStatic
import org.mockito.Mockito.`when`
import java.util.function.LongSupplier

private const val INCH = 0.0254

private fun field(type: Class<*>, name: String, from: Any): Any? =
    type.getDeclaredField(name).apply { isAccessible = true }.get(from)

/**
 * Pedro reads System.nanoTime in two places the team's routines use: the length of a step (Follower)
 * and the timeout that ends a path that has nearly settled (Foresight's timer). A simulated run takes
 * a fraction of its simulated time, so both must follow the simulated clock. The rest is Pedro's own.
 */
private class SimFollower(real: Follower, private val nanos: () -> Long) :
    Follower(real.localizer, real.drivetrain, real.algorithm()) {
    private var previous: Long? = null

    init {
        Foresight::class.java.getDeclaredField("timer").apply { isAccessible = true }.set(algorithm(), SimTimer(nanos))
    }

    override fun update() {
        val now = nanos()
        update(previous?.let { (now - it) / 1e9 } ?: 0.0)
        previous = now
    }
}

private class SimTimer(private val nanos: () -> Long) : Timer() {
    private var started = nanos()
    // Timer's constructor calls reset before this class has its fields; started is set right after.
    @Suppress("UNNECESSARY_SAFE_CALL", "USELESS_ELVIS")
    override fun reset() { started = nanos?.invoke() ?: 0L }
    override fun nanoseconds(): Long = nanos() - started
}

/** Makes the followers that pedro/Constants creates run on [nanos]. Holds on the calling thread until closed. */
private fun pedroOnSimulatedTime(nanos: () -> Long): MockedStatic<Constants> = mockStatic(Constants::class.java) {
    val made = CALLS_REAL_METHODS.answer(it)
    if (made is Follower) SimFollower(made, nanos) else made
}

/** Runs a real autonomous OpMode, with the real Pedro follower, on simulated hardware. */
class SimAuto(
    private val type: Class<out GuardedAuto>,
    private val params: SimParams = SimParams(),
    private val balls: List<SimBall> = emptyList(),
    /** Where the robot really stands, relative to where the OpMode believes it starts (robot frame). */
    private val placement: SimPose = SimPose(0.0, 0.0, 0.0),
    private val cameraPitchErrorDeg: Double = 0.0,
    private val periodSeconds: Double = 30.0,
    private val eachLoop: (SimAuto) -> Unit = {},
    /** Learn where the OpMode starts once per class, not every run. INIT then takes the Pinpoint's 0.5 s reset only once. */
    private val reuseStart: Boolean = false,
) {
    private companion object {
        val starts = java.util.concurrent.ConcurrentHashMap<Class<*>, SimPose>()
    }

    lateinit var world: SimWorld; private set
    lateinit var trace: SimTrace; private set
    val telemetry = SimTelemetry()
    var ballCamera: SimBallCamera? = null; private set
    /** When the routine finished, in seconds from START; null when it never did. */
    var finishedAt: Double? = null; private set
    var target: Pose? = null; private set
    var error: String? = null; private set
    /** What the auto dog drives at now, in field inches. */
    var aim: Pair<Double, Double>? = null; private set
    private val clock = LongSupplier { world.nanos }

    private fun create(): GuardedAuto {
        val constructors = type.declaredConstructors.onEach { it.isAccessible = true }
        fun taking(vararg types: Class<*>) = constructors.firstOrNull { it.parameterTypes.contentEquals(types) }
        val auto = taking(LongSupplier::class.java)?.newInstance(clock)
            ?: taking(Boolean::class.java, LongSupplier::class.java)?.newInstance(false, clock)
            ?: taking()?.newInstance()?.also {
                // On the wall clock its timers would hardly move during a run. The backup autos have none.
                check(it is BioBuzzBackupAuto) { "${type.simpleName} takes no clock" }
            }
        return auto as GuardedAuto
    }

    private fun withCamera(block: () -> Unit) = mockConstruction(AutoDogCamera::class.java) { camera, _ ->
        val sim = checkNotNull(ballCamera)
        `when`(camera.processor).thenReturn(sim.processor)
        `when`(camera.lock).thenReturn(mock(CameraLock::class.java))
        `when`(camera.status).thenReturn("simulated")
    }.use { pedroOnSimulatedTime { world.nanos }.use { block() } }

    /** The route records its starting pose in INIT and applies it once Pinpoint is ready at START. */
    private fun startPose(): SimPose {
        world = SimWorld(params, SimPose(0.0, 0.0, 0.0))
        ballCamera = SimBallCamera(world)
        val probe = create()
        probe.hardwareMap = SimHardware(world).map
        probe.telemetry = telemetry.telemetry
        withCamera { probe.init() }
        val pose = field(GuardedAuto::class.java, "startingPose", probe) as Pose?
        val start = pose?.let { SimPose(it.x(), it.y(), it.heading()) } ?: world.odometry
        probe.stop()
        telemetry["Auto error"]?.let { throw AssertionError("${type.simpleName} failed in INIT: $it") }
        return start
    }

    fun run(title: String, description: String, alliance: String, id: String = type.simpleName): SimAuto {
        val start = if (reuseStart) starts.getOrPut(type) { startPose() } else startPose()
        world = SimWorld(params, start * placement, balls)
        val hardware = SimHardware(world)
        val camera = SimBallCamera(world, cameraPitchErrorDeg).also { ballCamera = it }
        trace = SimTrace(id, title, description, type.simpleName, alliance, world)
        val auto = create()
        auto.hardwareMap = hardware.map
        auto.telemetry = telemetry.telemetry
        withCamera {
            auto.gamepad2 = Gamepad().apply { x = true; y = true }
            auto.init()
            auto.init_loop() // Centered turret and closed blocker on the simulated robot.
            auto.gamepad2.x = false
            auto.gamepad2.y = false
            auto.start()
            var path: Path? = null
            var voltageAt = 0.0
            while (world.t < periodSeconds) {
                eachLoop(this)
                if (type.superclass == AutoDogTestAuto::class.java) camera.update()
                val shooter = field(GuardedAuto::class.java, "shooter", auto) as ShooterSubsystem?
                if (world.t >= voltageAt) {
                    voltageAt = world.t + 0.25
                    hardware.pollBattery()
                    shooter?.batteryVoltage?.pollOnce()
                }
                auto.loop()
                val follower = field(GuardedAuto::class.java, "follower", auto) as Follower?
                // A follower that is not on a path may throw or return its last one; both are fine here.
                if (follower?.following() == true) follower.currentPath()?.takeIf { it !== path }?.let {
                    path = it
                    target = it.endPose()
                    trace.addPath(it)
                }
                aim = aim(auto)
                val phase = field(GuardedAuto::class.java, "phase", auto) as String
                trace.record(phase.removePrefix("LOOP "), shooter?.targetRpm ?: 0.0, aim)
                // GuardedAuto also clears its command on failure. A safe stop is not a completed route.
                val failure = telemetry["Auto error"]
                if (failure != null) {
                    world.event("error", failure)
                    break
                }
                if (finishedAt == null && field(GuardedAuto::class.java, "routine", auto) == null) {
                    finishedAt = world.t
                    world.event("end", "Routine finished")
                }
                // Watch the robot come to rest, or be held at its parking spot.
                if (finishedAt?.let { world.t > it + 1.0 } == true) break
                world.advance(world.loopTime())
            }
            auto.stop()
        }
        error = telemetry["Auto error"]
        return this
    }

    private fun aim(auto: GuardedAuto): Pair<Double, Double>? {
        if (auto !is AutoDogTestAuto) return null
        val eyes = field(AutoDogTestAuto::class.java, "eyes", auto) as PedroDogEyes?
        return eyes?.dog?.aim?.let { it.x / INCH to it.y / INCH }
    }

    val motorsOff get() = world.motors.values.all { it.power == 0.0 }
}

/** Tells both TeleOp vision pipelines, as a driver does in Panels, where the robot stands when START is pressed. */
fun <T> withTeleOpStart(start: SimPose, block: () -> T): T {
    val saved = Triple(AutoDogTuning.startXInches, AutoDogTuning.startYInches, AutoDogTuning.startHeadingDeg)
    val hive = Triple(HiveVisionTuning.odometryStartXInches, HiveVisionTuning.odometryStartYInches,
        HiveVisionTuning.odometryStartHeadingDegrees)
    AutoDogTuning.startXInches = start.x - SimWorld.FIELD / 2
    AutoDogTuning.startYInches = start.y - SimWorld.FIELD / 2
    AutoDogTuning.startHeadingDeg = Math.toDegrees(start.h)
    HiveVisionTuning.odometryStartXInches = AutoDogTuning.startXInches
    HiveVisionTuning.odometryStartYInches = AutoDogTuning.startYInches
    HiveVisionTuning.odometryStartHeadingDegrees = AutoDogTuning.startHeadingDeg
    try {
        return block()
    } finally {
        AutoDogTuning.startXInches = saved.first
        AutoDogTuning.startYInches = saved.second
        AutoDogTuning.startHeadingDeg = saved.third
        HiveVisionTuning.odometryStartXInches = hive.first
        HiveVisionTuning.odometryStartYInches = hive.second
        HiveVisionTuning.odometryStartHeadingDegrees = hive.third
    }
}

/**
 * Runs the match TeleOp loop by loop: read, NextFTC command pass, commit. As in TeleOpTestRig, the
 * OpMode's own runOpMode is not used (it needs the Robot Controller app), and Panels gets nothing.
 */
class SimTeleOp(
    val world: SimWorld, hiveCamera: Boolean = false, ballCamera: Boolean = false,
    automaticMode: Boolean = false
) : AutoCloseable {
    val telemetry = SimTelemetry()
    // The original chassis-aim scenarios exercise push detection without beam sensors.
    private val hardware = SimHardware(world, SimRobotConfig(beams = automaticMode))
    private val nanoTime = { world.nanos }
    private val op = BioBuzzTeleOp(LoopProfiler(nanoTime), TelemetryRefresh(nanoTime), false, nanoTime)
    val g1 = Gamepad()
    val g2 = Gamepad()
    private val millis = { world.nanos / 1e6 }
    // TeleOpVision reads this static clock. The mock holds on the thread that made it.
    private val bridge = mockStatic(SnapScriptBridge::class.java) {
        if (it.method.name == "monotonicMillis") millis() else CALLS_REAL_METHODS.answer(it)
    }
    private val pedro = pedroOnSimulatedTime(nanoTime)
    // RobotLog needs Android. The timing report writes to it once a second.
    private val log = mockStatic(RobotLog::class.java)
    val hive = if (hiveCamera) SimHiveCamera(world, millis) else null
    val balls = if (ballCamera) SimBallCamera(world) else null
    private val dog = balls?.let { TeleOpAutoDog(it.processor, null) { world.nanos / 1e9 } }
    val shooter: ShooterSubsystem
    private var voltageAt = 0.0
    private var closed = false

    init {
        op.hardwareMap = hardware.map
        op.telemetry = telemetry.telemetry
        op.gamepad1 = g1
        op.gamepad2 = g2
        op.configureRobot({ Constants.createPinpointLocalizer(hardware.map) }, { hive?.camera }, { dog }, automaticMode)
        g2.y = true
        op.onWaitForStart()
        g2.y = false
        shooter = field(BioBuzzTeleOp::class.java, "shooter", op) as ShooterSubsystem
        op.onStartButtonPressed()
    }

    fun loop() {
        balls?.update()
        hive?.update()
        if (world.t >= voltageAt) {
            voltageAt = world.t + 0.25
            hardware.pollBattery()
            shooter.batteryVoltage.pollOnce()
        }
        op.beginFrame()
        CommandManager.run()
        op.onUpdate()
        world.advance(world.loopTime())
    }

    val aim: Pair<Double, Double>? get() = dog?.aim?.let {
        // From the frame the TeleOp was told it started in to where the robot really is.
        val field = Math.toRadians(AutoDogTuning.startHeadingDeg)
        val half = 72.0
        val told = SimPose(AutoDogTuning.startXInches + half, AutoDogTuning.startYInches + half, field)
        val p = world.odometryToField * told.inverse() * SimPose(it.x / INCH, it.y / INCH, 0.0)
        p.x to p.y
    }

    val stage get() = when {
        g2.a && dog != null -> "auto dog"
        g1.right_bumper || g1.y -> if (shooter.feedReady) "shooting" else "spinning up"
        else -> "driving"
    }

    override fun close() {
        if (closed) return
        closed = true
        try { op.onStop() } finally {
            CommandManager.cancelAll()
            listOf(bridge, pedro, log).forEach { it.close() }
        }
    }
}

/**
 * The webcam that a TeleOp opens while a [SimTeleOpRun] is open: it has chosen its own exposure, gain and
 * white balance, and its controls only remember what they were told, in [calls]. The lock on them is the real one.
 */
class SimBallWebcam(
    private val chosenExposureUs: Long = 8_000, private val chosenGain: Int = 40, private val chosenWhiteBalanceK: Int = 4_500,
    var streaming: Boolean = true,
) {
    val calls = mutableListOf<String>()
    var closed = false; private set
    /** How many times the TeleOp opened it. */
    var opened = 0; private set

    private val exposure: ExposureControl = device {
        when (it.method.name) {
            "isExposureSupported", "isModeSupported" -> true
            "getExposure" -> chosenExposureUs
            "setMode" -> { calls += "exposure ${it.getArgument<Any>(0)}"; true }
            "setExposure" -> { calls += "exposure ${it.getArgument<Long>(0)} us"; true }
            else -> Unlisted
        }
    }
    private val gain: GainControl = device {
        when (it.method.name) {
            "getMinGain" -> 0
            "getMaxGain" -> 255
            "getGain" -> chosenGain
            "setGain" -> { calls += "gain ${it.getArgument<Int>(0)}"; true }
            else -> Unlisted
        }
    }
    private val whiteBalance: WhiteBalanceControl = device {
        when (it.method.name) {
            "getWhiteBalanceTemperature" -> chosenWhiteBalanceK
            "setMode" -> { calls += "white balance ${it.getArgument<Any>(0)}"; true }
            "setWhiteBalanceTemperature" -> { calls += "white balance ${it.getArgument<Int>(0)} K"; true }
            else -> Unlisted
        }
    }

    /** Makes every AutoDogCamera on this thread this one. */
    fun installed(): AutoCloseable = mockConstruction(AutoDogCamera::class.java) { camera, _ ->
        opened++
        val lock = CameraLock({ AutoDogTuning.cameraLock() }, { streaming }, { exposure }, { gain }, { whiteBalance })
        `when`(camera.isOpen).thenReturn(true)
        `when`(camera.processor).thenReturn(mock(BallVisionProcessor::class.java))
        `when`(camera.lock).thenReturn(lock)
        `when`(camera.status).thenReturn("simulated")
        `when`(camera.close()).thenAnswer { closed = true; null }
    }
}

/** What the real INIT, START and STOP need from this thread: the clocks Pedro and SnapScript read, and Android's log. */
private class SimStatics(world: SimWorld, extra: List<AutoCloseable>) : AutoCloseable {
    private val millis = { world.nanos / 1e6 }
    private val all = listOf<AutoCloseable>(
        mockStatic(SnapScriptBridge::class.java) {
            if (it.method.name == "monotonicMillis") millis() else CALLS_REAL_METHODS.answer(it)
        },
        pedroOnSimulatedTime { world.nanos },
        mockStatic(RobotLog::class.java),
    ) + extra

    override fun close() = all.reversed().forEach { it.close() }
}

/**
 * Runs the match TeleOp through its own lifecycle as the SDK does, by calling [BioBuzzTeleOp.runOpMode]
 * on this thread. Every pass of its loops advances the simulated clock by one loop time, so a run does not
 * depend on thread timing.
 *
 * Real: NextFTC's runOpMode and the hooks it calls on every component (preInit, postInit, the wait loop's
 * preWaitForStart and postWaitForStart, pre and postStartButtonPressed, preUpdate and postUpdate, preStop
 * and postStop); the TeleOp's onInit (its telemetry, configureRobot with the hardware map, finding the
 * ball camera and the Limelight, starting the battery reading), onWaitForStart (the ball camera's lock),
 * onStartButtonPressed, the loop, onStop, and the cleanup that runOpMode makes after it.
 *
 * Not run: the SDK's thread for the OpMode and OpModeManager (STOP sets the flag it sets, between two
 * passes), the Driver Station's copying of gamepads and sending of telemetry, opening the camera
 * (a [SimBallWebcam] stands in), Panels, and a hardware map made from the Robot Controller's configuration
 * ([SimRobotConfig] says what it holds). The battery reading's own thread polls on the wall clock, as on the
 * robot, next to the simulation's polls.
 */
class SimTeleOpRun(
    val world: SimWorld,
    config: SimRobotConfig = SimRobotConfig(),
    val webcam: SimBallWebcam? = if (config.ballCamera) SimBallWebcam() else null,
) : AutoCloseable {
    val telemetry = SimTelemetry()
    val hardware = SimHardware(world, config)
    val g1 = Gamepad()
    val g2 = Gamepad()
    private val nanoTime = { world.nanos }
    val op = BioBuzzTeleOp(LoopProfiler(nanoTime), TelemetryRefresh(nanoTime), false, nanoTime)
    private val statics = SimStatics(world, listOfNotNull(webcam?.installed()))
    private var voltageAt = 0.0

    /** The hooks that ran, in order. A pass of a loop is listed once, as "waitLoop" or "loop". */
    val lifecycle = mutableListOf<String>()
    /** Simulated time of the first pass of the wait loop and of START; null before that. */
    var firstWaitAt: Double? = null; private set
    var startedAt: Double? = null; private set
    var waitPasses = 0; private set
    var loopPasses = 0; private set
    /** What runOpMode threw, or null. */
    var failure: Throwable? = null; private set
    /** Null until onInit has made it. */
    val shooter: ShooterSubsystem? get() = field(BioBuzzTeleOp::class.java, "shooter", op) as ShooterSubsystem?

    init {
        op.hardwareMap = hardware.map
        op.telemetry = telemetry.telemetry
        op.gamepad1 = g1
        op.gamepad2 = g2
    }

    private fun flag(name: String) = Class.forName("com.qualcomm.robotcore.eventloop.opmode.OpModeInternal")
        .getDeclaredField(name).apply { isAccessible = true }.setBoolean(op, true)

    /** STOP on the Driver Station. */
    fun pressStop() = flag("stopRequested")

    /**
     * Presses INIT, waits, presses START, drives and presses STOP, all on this thread. [script] sets the
     * gamepads for the next pass, given the simulated time. START comes when [startWhen] first says so (by
     * default never); STOP when the time reaches [stopAt] seconds after INIT.
     */
    fun run(
        startWhen: (SimTeleOpRun) -> Boolean = { false },
        stopAt: Double = Double.POSITIVE_INFINITY,
        script: SimTeleOpRun.(Double) -> Unit = {},
    ): Throwable? {
        var started = false
        fun pass() {
            world.advance(world.loopTime())
            if (world.t >= voltageAt) {
                voltageAt = world.t + 0.25
                hardware.pollBattery()
                shooter?.batteryVoltage?.pollOnce()
            }
            script(world.t)
            if (world.t >= stopAt) pressStop()
            else if (!started && startWhen(this)) { started = true; flag("isStarted") }
        }
        fun note(hook: String) { if (lifecycle.lastOrNull() != hook) lifecycle += hook }
        op.addComponents(object : Component {
            override fun preInit() = note("preInit")
            override fun postInit() { note("postInit"); script(world.t) }
            override fun preWaitForStart() { note("waitLoop"); if (firstWaitAt == null) firstWaitAt = world.t }
            override fun postWaitForStart() {
                waitPasses++
                pass()
            }
            override fun preStartButtonPressed() = note("preStartButtonPressed")
            override fun postStartButtonPressed() { note("postStartButtonPressed"); startedAt = world.t; script(world.t) }
            override fun preUpdate() = note("loop")
            override fun postUpdate() { loopPasses++; pass() }
            override fun preStop() = note("preStop")
            override fun postStop() = note("postStop")
        })
        try {
            op.runOpMode()
        } catch (t: Throwable) {
            failure = t
        }
        return failure
    }

    override fun close() {
        try { CommandManager.cancelAll() } finally { statics.close() }
    }
}
