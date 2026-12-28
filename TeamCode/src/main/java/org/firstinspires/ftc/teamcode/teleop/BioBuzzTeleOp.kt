package org.firstinspires.ftc.teamcode.teleop

import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import org.firstinspires.ftc.teamcode.diagnostics.LoopTiming
import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
import org.firstinspires.ftc.teamcode.pedro.BufferedMecanum
import org.firstinspires.ftc.teamcode.hardware.HardwareFrame
import org.firstinspires.ftc.teamcode.hardware.BulkInputReader
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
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
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import org.firstinspires.ftc.teamcode.teleop.commands.DriverControlCommand
import org.firstinspires.ftc.teamcode.teleop.commands.ShooterIntakeCommand
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.ShootingDriveHold
import org.firstinspires.ftc.teamcode.teleop.diagnostics.TeleOpDiagnostics
import org.firstinspires.ftc.teamcode.teleop.vision.PedroHiveHeadingLock
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog

@TeleOp(name = "BioBuzz NextFTC Kotlin TeleOp")
class BioBuzzTeleOp internal constructor(
    private val profiler: LoopProfiler,
    private val telemetryRefresh: TelemetryRefresh,
    detailedLoggingAtStart: Boolean,
    /** Shot, feed and loop timing. The simulator supplies its own clock. */
    private val nanoTime: () -> Long = System::nanoTime
) : NextFTCOpMode() {
    // Matches start in light logging; press gamepad1 right stick to turn detailed logging on.
    constructor() : this(LoopProfiler(), TelemetryRefresh(), detailedLoggingAtStart = false)

    private lateinit var drive: DriveSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var pinpoint: Localizer
    private lateinit var vision: TeleOpVision
    // Auto Dog ball chase (hold gamepad 2 A); null when the ball camera is not configured.
    private var autoDog: TeleOpAutoDog? = null
    private lateinit var shootingHold: ShootingDriveHold
    private lateinit var driver: DriverControlCommand
    private lateinit var mechanisms: ShooterIntakeCommand
    private lateinit var bulkInputReader: BulkInputReader
    private val snapshotLocalizer = SnapshotLocalizer()
    private val bulkCaching = HubBulkCaching()
    private val hardwareFrame = HardwareFrame(::readInputs, ::writeOutputs)
    private val diagnostics = TeleOpDiagnostics()
    private val loopTiming = LoopTiming(nanoTime)
    private var computeStartedNanos: Long? = null
    private var previousDriveEncoderPositions: IntArray? = null
    private val driveEncoderDeltas = IntArray(4)
    private var g1 = ControlSnapshot()
    private var g2 = ControlSnapshot()
    private var publishTelemetry = false
    private var detailedLogging = detailedLoggingAtStart
    // Driver Station only, or Driver Station + Panels. Set in onInit; tests inject telemetry directly.
    private var driverStationTelemetry: Telemetry? = null
    private var fullTelemetry: Telemetry? = null
    private var previousLoggingButton = false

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

    override fun runOpMode() {
        var failure: Throwable? = null
        try {
            super.runOpMode()
        } catch (t: Throwable) {
            failure = t
            throw t
        } finally {
            val stopFailure = attemptCleanup(failure, ::safeStop)
            if (failure == null && stopFailure != null) throw stopFailure
        }
    }

    override fun onInit() {
        val driverStation = timedTelemetry(telemetry, LoopStage.DS_TELEMETRY_UPDATE)
        driverStationTelemetry = driverStation
        fullTelemetry = JoinedTelemetry(
            driverStation,
            timedTelemetry(PanelsTelemetry.ftcTelemetry, LoopStage.PANELS_TELEMETRY_UPDATE)
        )
        // Frames are selected by telemetryRefresh (every 50 or 100 ms). A shorter transmission
        // interval makes sure each selected frame is sent instead of dropped by timing jitter.
        fullTelemetry?.setMsTransmissionInterval(25)
        applyLoggingMode()
        configureRobot(
            createPinpoint = { Constants.createPinpointLocalizer(hardwareMap) },
            findCamera = { hardwareMap.tryGet(Limelight3A::class.java, "limelight")?.let(::SnapScriptVision) },
            findBallCamera = { TeleOpAutoDog.open(hardwareMap) { nanoTime() / 1e9 } }
        )
        shooter.startVoltagePolling()
        diagnostics.initFieldPlot()
        vision.start()
    }

    internal fun configureRobot(
        createPinpoint: () -> Localizer,
        findCamera: () -> SnapScriptVision?,
        findBallCamera: () -> TeleOpAutoDog? = { null }
    ) {
        drive = DriveSubsystem(hardwareMap)
        intake = IntakeSubsystem(hardwareMap)
        shooter = ShooterSubsystem(hardwareMap, nanoTime)
        shooter.loopProfiler = profiler
        drive.enablePhasedIo()
        intake.enablePhasedIo()
        shooter.enablePhasedIo()
        pinpoint = createPinpoint()
        val follower = Constants.create(snapshotLocalizer, BufferedMecanum(drive::requestWheelPowers))
        shootingHold = ShootingDriveHold(follower)
        val hubs = hardwareMap.getAll(LynxModule::class.java)
        bulkCaching.enableManual(hubs)
        bulkInputReader = BulkInputReader(hubs, listOf(shooter.flywheels.first()), drive.motors + shooter.flywheels)
        vision = TeleOpVision(findCamera())
        autoDog = findBallCamera()
        driver = DriverControlCommand(drive, snapshotLocalizer, shootingHold, PedroHiveHeadingLock(follower), vision, profiler, autoDog)
        mechanisms = ShooterIntakeCommand(shooter, intake, drive, profiler, nanoTime) { driver.chasingTarget }
        addComponents(SubsystemComponent(drive, intake, shooter))
    }

    // Point the robot at the field during init: the ball camera locks its exposure from that view.
    override fun onWaitForStart() {
        autoDog?.updateCameraLock()
    }

    override fun onStartButtonPressed() {
        autoDog?.reset()
        shooter.startBlockerControl()
        vision.reset()
        diagnostics.clearFieldPlot()
        loopTiming.reset()
        telemetryRefresh.reset()
        profiler.reset()
        diagnostics.resetTimings()
        profiler.measure(LoopStage.LOCATION_RESET) { pinpoint.setPose(Pose.zero()) }
        // Intake assist uses this frame's drive request.
        driver.schedule()
        mechanisms.schedule()
    }

    internal fun beginFrame() {
        profiler.beginLoop()
        hardwareFrame.begin()
        computeStartedNanos = profiler.nanoTime()
    }

    private fun readInputs() = profiler.measure(LoopStage.READ_INPUTS) {
        g1 = ControlSnapshot.capture(gamepad1)
        g2 = ControlSnapshot.capture(gamepad2)
        updateLoggingToggle(g1.right_stick_button)
        publishTelemetry = telemetryRefresh.isDue()
        driver.sampleControls(g1, g2)
        mechanisms.sampleControls(g1, g2)
        val includeDiagnostics = publishTelemetry && detailedLogging
        val velocityControl = mechanisms.needsVelocityFeedback
        // Fetch each required hub once, before decoding any cached motor feedback.
        profiler.measure(LoopStage.BULK_READ) { bulkInputReader.read(includeDiagnostics, velocityControl) }
        shooter.beginFrame(readFeedback = velocityControl, includeDiagnostics = includeDiagnostics)
        if (includeDiagnostics) profiler.measure(LoopStage.DRIVE_ENCODERS) { sampleDriveEncoders() }
        profiler.measure(LoopStage.PINPOINT) {
            pinpoint.update()
            snapshotLocalizer.capture(pinpoint.state())
        }
        profiler.measure(LoopStage.VISION_ESTIMATES) {
            // Include the toggle's frame so heading lock can engage in the same loop.
            vision.update(snapshotLocalizer.pose(), driver.hiveAutoAim.enabled || g1.dpad_right)
            autoDog?.update(snapshotLocalizer.pose())
        }
    }

    private fun sampleDriveEncoders() {
        val previous = previousDriveEncoderPositions
        val positions = previous ?: IntArray(driveEncoderDeltas.size)
        for (i in positions.indices) {
            val position = drive.motors[i].currentPosition
            driveEncoderDeltas[i] = if (previous == null) 0 else position - positions[i]
            positions[i] = position
        }
        previousDriveEncoderPositions = positions
    }

    private fun writeOutputs() = profiler.measure(LoopStage.WRITE_OUTPUTS) {
        profiler.measure(LoopStage.DRIVE_OUTPUT) { drive.commitOutputs() }
        shooter.commitOutputs()
        profiler.measure(LoopStage.INTAKE_OUTPUT) { intake.commitOutputs() }
    }

    override fun onUpdate() {
        computeStartedNanos?.let { profiler.record(LoopStage.COMPUTE, profiler.nanoTime() - it) }
        computeStartedNanos = null
        hardwareFrame.commit()
        loopTiming.update()
        if (!publishTelemetry) return
        publishTelemetry = false
        profiler.measure(LoopStage.TELEMETRY_BUILD) {
            if (detailedLogging) {
                profiler.measure(LoopStage.DRIVE_TELEMETRY) {
                    diagnostics.addDriveRows(telemetry, snapshotLocalizer.pose(), driveEncoderDeltas, driver)
                }
                diagnostics.addVisionRows(telemetry, vision.frame, vision.odometryFieldPose, vision.fusedFieldPose)
                diagnostics.addDetailedOverview(
                    telemetry, shooter, loopTiming, driver.holdingPosition,
                    mechanisms.intakePower, mechanisms.intakeAssistEnabled
                )
                diagnostics.addShooterRows(telemetry, shooter, mechanisms.shooterControls, mechanisms.shooterPower, g1, g2)
            } else {
                diagnostics.addLoopInterval(telemetry, loopTiming)
            }
            if (autoDog == null && (detailedLogging || gamepad2.a)) telemetry.addData("Auto dog (hold G2 A)", "OFF: no ball camera")
            autoDog?.let { dog ->
                telemetry.addData("Auto dog (hold G2 A)", "%s: %s", if (driver.chasing) "CHASING" else "ready", dog.describeTarget())
                if (detailedLogging) telemetry.addData("Auto dog camera / mode", "%s / %s", dog.cameraStatus, dog.chaseModeLabel)
            }
            diagnostics.addTimingRows(telemetry, profiler)
        }
        profiler.measure(LoopStage.TELEMETRY_UPDATE) { telemetry.update() }
        if (detailedLogging) diagnostics.drawField(profiler, vision.odometryFieldPose, vision.frame, vision.fusedFieldPose)
    }

    private fun updateLoggingToggle(pressed: Boolean) {
        if (pressed && !previousLoggingButton) {
            detailedLogging = !detailedLogging
            // Resume deltas from a fresh baseline after diagnostic reads were skipped.
            previousDriveEncoderPositions = null
            diagnostics.clearFieldPlot()
            telemetry.clearAll()
            val previous = telemetry
            applyLoggingMode()
            telemetryRefresh.reset()
            if (telemetry !== previous) telemetry.clearAll()
        }
        previousLoggingButton = pressed
    }

    /** Light mode: Driver Station only at 10 Hz. Detailed mode: Driver Station + Panels at 20 Hz. */
    private fun applyLoggingMode() {
        telemetryRefresh.periodNanos =
            if (detailedLogging) TelemetryRefresh.DETAILED_PERIOD_NANOS else TelemetryRefresh.MATCH_PERIOD_NANOS
        val target = if (detailedLogging) fullTelemetry else driverStationTelemetry
        if (target != null) telemetry = target
    }

    private fun timedTelemetry(delegate: Telemetry, stage: LoopStage): Telemetry =
        object : Telemetry by delegate {
            override fun update(): Boolean = profiler.measure(stage) { delegate.update() }
        }

    /** Try every safe output even if another device throws and bypass cached output equality. */
    private fun safeStop() {
        val actions = listOf<() -> Unit>(
            { CommandManager.cancelAll() },
            { if (::vision.isInitialized) vision.stop() },
            { autoDog?.close() },
            { if (::shooter.isInitialized) shooter.stopVoltagePolling() },
            { if (::shootingHold.isInitialized) shootingHold.stop() },
            { if (::drive.isInitialized) drive.forceStop() },
            { if (::intake.isInitialized) intake.forceStop() },
            { if (::shooter.isInitialized) shooter.forceStop() },
            bulkCaching::restore
        )
        val failure = actions.fold<_, Throwable?>(null) { previous, action -> attemptCleanup(previous, action) }
        failure?.let { throw it }
    }

    override fun onStop() = safeStop()
}
