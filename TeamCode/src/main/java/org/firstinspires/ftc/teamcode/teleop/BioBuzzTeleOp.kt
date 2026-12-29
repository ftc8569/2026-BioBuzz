package org.firstinspires.ftc.teamcode.teleop

import org.firstinspires.ftc.teamcode.teleop.controls.ShooterControls
import org.firstinspires.ftc.teamcode.hardware.BulkPorts
import org.firstinspires.ftc.teamcode.hardware.HubFrame
import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
import org.firstinspires.ftc.teamcode.pedro.BufferedMecanum
import org.firstinspires.ftc.teamcode.hardware.AsyncSdkReads
import org.firstinspires.ftc.teamcode.hardware.HardwareFrame
import org.firstinspires.ftc.teamcode.hardware.BulkInputReader
import org.firstinspires.ftc.teamcode.hardware.BulkReadGrace
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import dev.nextftc.core.commands.CommandManager
import dev.nextftc.core.components.Component
import dev.nextftc.core.components.SubsystemComponent
import dev.nextftc.ftc.NextFTCOpMode
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.FlowerDescorer
import org.firstinspires.ftc.teamcode.hardware.BLOCKER_REFERENCE_PROMPT
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import org.firstinspires.ftc.teamcode.teleop.commands.AutomaticMatchControl
import org.firstinspires.ftc.teamcode.teleop.commands.DriverControlCommand
import org.firstinspires.ftc.teamcode.teleop.commands.ShooterIntakeCommand
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.PressEdge
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning
import org.firstinspires.ftc.teamcode.teleop.controls.ShootingDriveHold
import org.firstinspires.ftc.teamcode.teleop.diagnostics.TeleOpDiagnostics
import org.firstinspires.ftc.teamcode.teleop.vision.PedroHiveHeadingLock
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog

@TeleOp(name = "BioBuzz NextFTC Kotlin TeleOp")
open class BioBuzzTeleOp @JvmOverloads internal constructor(
    private val profiler: LoopProfiler,
    private val telemetryRefresh: TelemetryRefresh,
    detailedLoggingAtStart: Boolean,
    /** Shot, feed and loop timing. The simulator supplies its own clock. */
    private val nanoTime: () -> Long = System::nanoTime,
    /** Camera and odometry timestamps must share the SnapScript clock origin. */
    private val visionMillis: () -> Double = { SnapScriptBridge.monotonicMillis() }
) : NextFTCOpMode() {
    // Matches start in light logging; press gamepad1 right stick to turn detailed logging on.
    constructor() : this(LoopProfiler(), TelemetryRefresh(), detailedLoggingAtStart = false)

    internal open val asynchronous = false
    internal open fun createReader(hubs: List<LynxModule>): AsyncSdkReads? {
        if (!asynchronous) return null
        val device = hardwareMap.get(GoBildaPinpointDriver::class.java, "pinpoint")
        return AsyncSdkReads(hubs, pinpoint, device, profiler, visionMillis)
    }

    private var reader: AsyncSdkReads? = null
    private var poseReady = false
    private var drivePorts = emptyList<BulkPorts.Port>()
    private lateinit var drive: DriveSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var pinpoint: Localizer
    private lateinit var vision: TeleOpVision
    private lateinit var driver: DriverControlCommand
    private var autoDog: TeleOpAutoDog? = null
    private lateinit var mechanisms: ShooterIntakeCommand
    private lateinit var bulkInputReader: BulkInputReader
    private val bulkGrace = BulkReadGrace()
    private lateinit var pollenSensors: PollenSensors
    private var flowerDescorer: FlowerDescorer? = null
    private var automaticMatch: AutomaticMatchControl? = null
    private var pinpointDevice: GoBildaPinpointDriver? = null
    private var lastOdometryNanos = 0L
    private var sampledOdometry = false
    private val snapshotLocalizer = SnapshotLocalizer()
    private val bulkCaching = HubBulkCaching()
    private val hardwareFrame = HardwareFrame(::readInputs, ::writeOutputs)
    private val diagnostics = TeleOpDiagnostics()
    private var computeStartedNanos = 0L
    private var previousDriveEncoderPositions: IntArray? = null
    private val driveEncoderDeltas = IntArray(4)
    private val g1 = ControlSnapshot()
    private val g2 = ControlSnapshot()
    private var publishTelemetry = false
    private var detailedLogging = detailedLoggingAtStart
    // Driver Station only, or Driver Station + Panels. Set in onInit; tests inject telemetry directly.
    private var driverStationTelemetry: Telemetry? = null
    private var fullTelemetry: Telemetry? = null
    private val toggleLogging = PressEdge()

    init {
        // NextFTC 1.0.0 also runs the manager's postUpdate. Keep the explicit scheduler
        // pass between read and write and delegate the manager's other lifecycle hooks.
        val defaultComponents = components.toList()
        (components as MutableSet<Component>).clear()
        addComponents(
            object : Component {
                override fun preUpdate() = beginFrame()
                override fun postUpdate() = profiler.endLoop()
            },
            *defaultComponents.map { component ->
                if (component === CommandManager) object : Component by component {
                    override fun postUpdate() = Unit
                    // Cancel directly so no controller executes outside a sampled frame.
                    override fun postStop() = CommandManager.cancelAll()
                } else component
            }.toTypedArray()
        )
        // The timer is first, so reverse postUpdate ordering ends it last.
    }

    // NextFTC 1.0.0 replaces every Exception with an untyped RuntimeException.
    // This private signal exits the scheduler before an incomplete frame can commit.
    private class StopDuringBulkRead : Throwable()

    override fun runOpMode() {
        var failure: Throwable? = null
        try {
            super.runOpMode()
        } catch (_: StopDuringBulkRead) {
            // Normal Stop. The finally block still forces outputs off and stops the reader.
        } catch (t: Throwable) {
            failure = t
            throw t
        } finally {
            val stopFailure = attemptCleanup(failure, ::safeStop)
            if (failure == null) stopFailure?.let { throw it }
        }
    }

    override fun onInit() {
        val driverStation = timedTelemetry(telemetry, LoopStage.DS_TELEMETRY_UPDATE)
        driverStationTelemetry = driverStation
        fullTelemetry = JoinedTelemetry(
            driverStation,
            timedTelemetry(PanelsTelemetry.ftcTelemetry, LoopStage.PANELS_TELEMETRY_UPDATE)
        )
        // Frames are selected by telemetryRefresh (every 100 or 200 ms). A shorter transmission
        // interval makes sure each selected frame is sent instead of dropped by timing jitter.
        fullTelemetry?.setMsTransmissionInterval(25)
        configureRobot(
            createPinpoint = { Constants.createPinpointLocalizer(hardwareMap) },
            findCamera = { hardwareMap.tryGet(Limelight3A::class.java, "limelight")?.let(::SnapScriptVision) },
            findBallCamera = { TeleOpAutoDog.open(hardwareMap) { nanoTime() / 1e9 } }
        )
        if (automaticMatch == null) pinpointDevice = hardwareMap.get(GoBildaPinpointDriver::class.java, "pinpoint")
        shooter.startVoltagePolling()
        diagnostics.initFieldPlot()
        vision.start()
    }

    internal fun configureRobot(
        createPinpoint: () -> Localizer,
        findCamera: () -> SnapScriptVision?,
        findBallCamera: () -> TeleOpAutoDog? = { null },
        automaticMode: Boolean = MatchTeleOpTuning.enabled,
        shooterControls: ShooterControls = ShooterControls()
    ) {
        applyLoggingMode()
        drive = DriveSubsystem(hardwareMap)
        intake = IntakeSubsystem(hardwareMap)
        shooter = ShooterSubsystem(hardwareMap, nanoTime)
        flowerDescorer = FlowerDescorer.find(hardwareMap, nanoTime)
        shooter.loopProfiler = profiler
        drive.enablePhasedIo()
        intake.enablePhasedIo()
        shooter.enablePhasedIo()
        pinpoint = createPinpoint()
        val hubs = hardwareMap.getAll(LynxModule::class.java)
        bulkCaching.enableManual(hubs)
        val shooterEncoders = listOf(shooter.primaryEncoder, shooter.flywheels[1])
        val diagnosticMotors = if (automaticMode) shooterEncoders else shooterEncoders + drive.motors.drop(1)
        vision = TeleOpVision(findCamera(), visionMillis)
        autoDog = findBallCamera()
        pollenSensors = PollenSensors(hardwareMap, MatchTeleOpTuning.useFourthBeam)
        if (automaticMode) {
            automaticMatch = AutomaticMatchControl(hardwareMap, snapshotLocalizer, vision, pollenSensors) { nanoTime() / 1_000_000 }
            shooter.trimGain = MatchTeleOpTuning.flywheelTrimGain
            shooter.permitBlocker(false)
        }
        bulkInputReader = BulkInputReader(
            hubs, listOf(shooter.primaryEncoder), diagnosticMotors,
            readAll = pollenSensors.hasInputs || automaticMatch?.hasTurret == true
        )
        reader = createReader(hubs)
        if (reader != null) {
            val ports = BulkPorts(hubs)
            shooter.bind(ports)
            drivePorts = drive.motors.map(ports::motor)
            pollenSensors.bind(ports)
            automaticMatch?.bind(ports)
        }
        val follower = Constants.create(snapshotLocalizer, BufferedMecanum(drive::requestWheelPowers))
        driver = DriverControlCommand(
            drive, snapshotLocalizer, ShootingDriveHold(follower), PedroHiveHeadingLock(follower),
            vision, profiler, autoDog, automaticMode, pollenSensors
        )
        mechanisms = ShooterIntakeCommand(shooter, intake, drive, profiler, automaticMatch, nanoTime, shooterControls) {
            driver.chasingTarget
        }
        addComponents(SubsystemComponent(drive, intake, shooter))
    }

    override fun onWaitForStart() {
        autoDog?.updateCameraLock()
        shooter.sampleBlockerReference(gamepad2.y)
        telemetry.addData("Blocker reference", if (shooter.blockerReferenced) "Closed confirmed" else BLOCKER_REFERENCE_PROMPT)
        telemetry.update()
    }

    override fun onStartButtonPressed() {
        autoDog?.reset()
        shooter.startBlockerControl()
        flowerDescorer?.start(gamepad1.back)
        vision.reset()
        sampledOdometry = false
        diagnostics.clearFieldPlot()
        telemetryRefresh.reset()
        profiler.reset()
        diagnostics.resetTimings()
        profiler.measure(LoopStage.LOCATION_RESET) { pinpoint.setPose(Pose.zero()) }
        reader?.start()
        // Manual intake assist uses the scheduled driver's request from this frame.
        driver.schedule()
        mechanisms.schedule()
    }

    internal fun beginFrame() {
        profiler.beginLoop()
        hardwareFrame.begin()
        computeStartedNanos = profiler.nanoTime()
    }

    private fun readInputs() = profiler.measure(LoopStage.READ_INPUTS) {
        g1.capture(gamepad1)
        g2.capture(gamepad2)
        val match = automaticMatch
        driver.sampleControls(g1, g2)
        // Ordinary Sideswipe driving needs no sensor feedback. Chase waits for this frame's pose.
        if (driver.directDrive && reader == null) driver.commitDirectDrive()
        updateLoggingToggle(g1.right_stick_button)
        publishTelemetry = telemetryRefresh.isDue()
        mechanisms.sampleControls(g1, g2)
        val includeDiagnostics = publishTelemetry && detailedLogging
        val velocityControl = mechanisms.needsVelocityFeedback
        // Fetch each required hub once, before decoding any cached motor feedback.
        val frame = profiler.measure(LoopStage.BULK_READ) {
            try {
                val session = reader
                if (session != null) session.beginFrame() else {
                    bulkCaching.clear()
                    bulkInputReader.read(includeDiagnostics, velocityControl)
                    bulkGrace.succeeded()
                    null
                }
            } catch (failure: AsyncSdkReads.ReadFailure) {
                if (isStopRequested) throw StopDuringBulkRead()
                // The SDK reader has its own snapshot age limit.
                if (reader != null || !bulkGrace.tolerate(nanoTime())) throw failure
                null
            }
        }
        // The SDK caches a failed packet's zeroes. Decode nothing from the hubs on this frame.
        val feedbackValid = !bulkGrace.holding
        if (driver.directDrive && frame != null) driver.commitDirectDrive()
        shooter.beginFrame(
            readFeedback = velocityControl && feedbackValid,
            includeDiagnostics = includeDiagnostics && feedbackValid, frame = frame
        )
        if (includeDiagnostics && match == null && feedbackValid) {
            profiler.measure(LoopStage.DRIVE_ENCODERS) { sampleDriveEncoders(frame) }
        }
        profiler.measure(LoopStage.MATCH_INPUTS) {
            val sampleTimeMs = nanoTime() / 1_000_000
            if (feedbackValid) {
                pollenSensors.sample(if (frame == null) sampleTimeMs else frame.started / 1_000_000, frame)
                match?.sample(sampleTimeMs, frame)
            } else match?.holdFeedback(sampleTimeMs)
        }
        val projectForAim = if (match != null) g1.right_bumper && !g1.a
            else driver.hiveAutoAim.enabled || g1.dpad_right
        val now = profiler.nanoTime()
        // Keep pose history for the next shot, without an I2C transaction on each idle drive frame.
        if (reader != null || match == null || projectForAim || driver.chasing || !sampledOdometry || now - lastOdometryNanos !in 0L until 20_000_000L) {
            sampleOdometryAndVision(projectForAim)
            lastOdometryNanos = profiler.nanoTime()
            sampledOdometry = true
        }
    }

    private fun sampleOdometryAndVision(projectForAim: Boolean) {
        var poseSeconds: Double? = null
        val odometryMillis = profiler.measure(LoopStage.PINPOINT) {
            val stream = reader
            if (stream == null) {
                pinpoint.update()
                val acquiredAt = visionMillis()
                snapshotLocalizer.capture(pinpoint.state())
                acquiredAt
            } else {
                val sample = stream.fresh()
                poseReady = sample != null
                if (sample != null) {
                    poseSeconds = sample.acquiredSeconds
                    snapshotLocalizer.capture(sample.state)
                }
                sample?.millis ?: visionMillis()
            }
        }
        profiler.measure(LoopStage.VISION_ESTIMATES) {
            val streamReady = if (reader != null) poseReady else null
            val odometryReady = automaticMatch?.samplePinpointReady(streamReady) ?: streamReady ?: pinpointDevice?.let {
                it.deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY
            } ?: true
            val pose = snapshotLocalizer.pose()
            vision.update(pose, odometryMillis, projectForAim, odometryReady)
            driver.samplePose(pose, odometryReady, poseSeconds)
        }
    }

    private fun sampleDriveEncoders(frame: HubFrame?) {
        val previous = previousDriveEncoderPositions
        val positions = previous ?: IntArray(driveEncoderDeltas.size)
        for (i in 1 until positions.size) {
            val position = frame?.position(drivePorts[i]) ?: drive.motors[i].currentPosition
            driveEncoderDeltas[i] = if (previous == null) 0 else position - positions[i]
            positions[i] = position
        }
        previousDriveEncoderPositions = positions
    }

    private fun writeOutputs() = profiler.measure(LoopStage.WRITE_OUTPUTS) {
        if (!driver.directDrive) profiler.measure(LoopStage.DRIVE_OUTPUT) { drive.commitOutputs() }
        automaticMatch?.write()
        shooter.commitOutputs()
        mechanisms.recordBlockerCommit()
        profiler.measure(LoopStage.INTAKE_OUTPUT) { intake.commitOutputs() }
        automaticMatch?.recordRollerCommit(mechanisms.intakePower)
        flowerDescorer?.update(g1.back)
    }

    override fun onUpdate() {
        profiler.record(LoopStage.COMPUTE, profiler.nanoTime() - computeStartedNanos)
        hardwareFrame.commit()
        if (!publishTelemetry) {
            if (detailedLogging && telemetryRefresh.fieldDue()) {
                diagnostics.drawField(profiler, vision.odometryFieldPose, vision.frame, vision.fusedFieldPose)
            }
            return
        }
        publishTelemetry = false
        profiler.measure(LoopStage.TELEMETRY_BUILD) {
            telemetry.addData("Loop interval (ms)", "%.2f", profiler.latestIntervalMs)
            if (detailedLogging) {
                if (automaticMatch == null) {
                    profiler.measure(LoopStage.DRIVE_TELEMETRY) {
                        diagnostics.addDriveRows(telemetry, snapshotLocalizer.pose(), driveEncoderDeltas, driver)
                    }
                }
                diagnostics.addVisionRows(telemetry, vision.frame, vision.odometryFieldPose, vision.fusedFieldPose)
                diagnostics.addDetailedOverview(
                    telemetry, driver.holdingPosition,
                    mechanisms.intakePower, mechanisms.intakeAssistEnabled
                )
                diagnostics.addShooterRows(telemetry, shooter, mechanisms.shooterControls)
            }
            if (bulkGrace.holding) telemetry.addLine("Hub read failed. Holding last sensor values.")
            if (reader != null) telemetry.addData("SDK Pinpoint", if (poseReady) "READY" else "Unavailable or stale")
            if (!shooter.blockerReferenced) telemetry.addLine("Blocker unconfirmed. Confirm in INIT.")
            flowerDescorer?.let { telemetry.addData("Flower descorer (G1 Back)", it.status) }
            diagnostics.addPollenSlots(telemetry, pollenSensors)
            automaticMatch?.addTelemetry(telemetry, detailedLogging)
            if (autoDog == null && (detailedLogging || g2.a)) telemetry.addData("Auto dog (hold G2 A)", "OFF: no ball camera")
            autoDog?.let { dog ->
                telemetry.addData("Auto dog (hold G2 A)", "%s: %s", driver.chaseStatus, dog.describeTarget())
                if (detailedLogging) telemetry.addData("Auto dog camera / mode", "%s / %s", dog.cameraStatus, dog.chaseModeLabel)
            }
            diagnostics.addTimingRows(telemetry, profiler, detailedLogging, reader)
        }
        profiler.measure(LoopStage.TELEMETRY_UPDATE) { telemetry.update() }
    }

    private fun updateLoggingToggle(pressed: Boolean) {
        if (toggleLogging.sample(pressed)) {
            detailedLogging = !detailedLogging
            // Resume deltas from a fresh baseline after diagnostic reads were skipped.
            previousDriveEncoderPositions = null
            diagnostics.clearFieldPlot()
            diagnostics.resetTimings()
            telemetry.clearAll()
            val previous = telemetry
            applyLoggingMode()
            telemetryRefresh.reset()
            if (telemetry !== previous) telemetry.clearAll()
        }
    }

    /** Light mode: Driver Station only at 5 Hz. Detailed mode: Driver Station + Panels at 10 Hz. */
    private fun applyLoggingMode() {
        telemetryRefresh.periodNanos =
            if (detailedLogging) TelemetryRefresh.TELEOP_DETAIL_NANOS else TelemetryRefresh.MATCH_PERIOD_NANOS
        val target = if (detailedLogging) fullTelemetry else driverStationTelemetry
        if (target != null) telemetry = target
    }

    private fun timedTelemetry(delegate: Telemetry, stage: LoopStage): Telemetry =
        object : Telemetry by delegate {
            override fun update(): Boolean = profiler.measure(stage) { delegate.update() }
        }

    /** Try every safe output even if another device throws and bypass cached output equality. */
    private fun safeStop() {
        reader?.requestStop()
        flowerDescorer?.cancel()
        if (::shooter.isInitialized) shooter.cancelBlockerMotion()
        val actions = listOf<() -> Unit>(
            { CommandManager.cancelAll() },
            { if (::shooter.isInitialized) shooter.stopVoltagePolling() },
            { if (::driver.isInitialized) driver.releaseHold() },
            { if (::drive.isInitialized) drive.forceStop() },
            { if (::intake.isInitialized) intake.forceStop() },
            { if (::shooter.isInitialized) shooter.forceStop() },
            { automaticMatch?.stop() },
            { if (::vision.isInitialized) vision.stop() },
            { autoDog?.close(); autoDog = null },
            { reader?.close(); reader = null },
            bulkCaching::restore
        )
        val failure = actions.fold<_, Throwable?>(null) { previous, action -> attemptCleanup(previous, action) }
        failure?.let { throw it }
    }

    override fun onStop() = safeStop()
}

@TeleOp(name = "BioBuzz Async SDK TeleOp", group = "Experimental")
class AsyncSdkTeleOp : BioBuzzTeleOp() {
    override val asynchronous = true
}
