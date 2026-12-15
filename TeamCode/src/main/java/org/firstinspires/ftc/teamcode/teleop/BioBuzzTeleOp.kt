package org.firstinspires.ftc.teamcode.teleop

import com.qualcomm.hardware.limelightvision.Limelight3A
import org.firstinspires.ftc.teamcode.vision.*
import kotlin.math.cos
import kotlin.math.sin
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.robotcore.external.Telemetry
import dev.nextftc.core.components.Component
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import com.qualcomm.robotcore.hardware.DcMotor
import dev.nextftc.core.commands.utility.LambdaCommand
import dev.nextftc.core.commands.CommandManager
import dev.nextftc.core.components.SubsystemComponent
import dev.nextftc.ftc.NextFTCOpMode
import com.qualcomm.hardware.lynx.LynxModule
import com.pedropathing.localization.Localizer
import org.firstinspires.ftc.teamcode.Subsytem.DriveSubsystem
import org.firstinspires.ftc.teamcode.Subsytem.IntakeSubsystem
import org.firstinspires.ftc.teamcode.Subsytem.FieldLocation
import org.firstinspires.ftc.teamcode.Subsytem.ShooterSubsystem

@TeleOp(name = "BioBuzz NextFTC Kotlin TeleOp")
class BioBuzzTeleOp : NextFTCOpMode() {
    private var hiveVision: SnapScriptVision? = null
    private var hiveVisionFrame = NO_CAMERA_FRAME
    private val visionFusion = VisionOdometryFusion()
    private var odometryFieldPose = RobotPose(0.0,0.0,0.0)
    private var fusedFieldPose = RobotPose(0.0,0.0,0.0)
    private val hiveAutoAim = HiveAutoAim()
    private var hiveHeadingLock: PedroHiveHeadingLock? = null
    private var hiveAimRequest = HiveAimRequest()
    private var visionPoseForAim: RobotPose? = null
    private var manualHiveTakeover = false
    private lateinit var shootingDriveHold: ShootingDriveHold
    private lateinit var drive: DriveSubsystem
    private lateinit var intake: IntakeSubsystem
    private lateinit var shooter: ShooterSubsystem
    private lateinit var pinpoint: Localizer
    private val snapshotLocalizer = SnapshotLocalizer()
    private val bulkCaching = HubBulkCaching()
    private var bulkInputReader = BulkInputReader(emptyList(), emptyList(), emptyList())
    private var hardwareFrame: HardwareFrame? = null
    private var computeStartedNanos: Long? = null
    private var location = FieldLocation(0.0, 0.0, 0.0)
    private var hiveLocation: FieldLocation? = null
    private var g1 = ControlSnapshot()
    private var g2 = ControlSnapshot()
    private lateinit var driveMotors: List<DcMotor>
    private var previousDriveEncoderPositions: IntArray? = null
    private val driveEncoderDeltas = IntArray(4)
    private var latestHeadingError: Double? = null
    private val telemetryRefresh = TelemetryRefresh()
    private var publishTelemetry = false
    private var previousXButtonPressed = false
    private var previousAimButtonPressed = false
    private var blueHiveHeading: Double? = null
    private var rotatingToBlueHive = false
    private var detailedLogging = true
    private var previousLoggingButton = false
    private val profiler = LoopProfiler()
    private val diagnostics = TeleOpDiagnostics()
    private val loopTiming = LoopTiming()
    private val blockerFeedDelay = BlockerFeedDelay()
    private val driveIntakeControls = DriveIntakeControls()
    private val shooterControls = ShooterControls()
    private val shooterMode: ShooterSubsystem.ControlMode get() = shooterControls.mode
    private var currentShooterPower = 0.0
    private var currentIntakePower = 0.0

    init {
        // NextFTC 1.0.0 runs CommandManager explicitly before onUpdate AND through
        // its default component's postUpdate. Keep the explicit pass and preserve
        // all other manager lifecycle hooks through delegation.
        val defaultComponents = components.toList()
        (components as MutableSet<Component>).clear()
        addComponents(
            object : Component {
                override fun preUpdate() {
                    profiler.beginLoop()
                    hardwareFrame?.begin()
                    computeStartedNanos = profiler.nanoTime()
                }
                override fun postUpdate() = profiler.endLoop()
            },
            *defaultComponents.map { component ->
                if (component === CommandManager) object : Component by component {
                    override fun postUpdate() = Unit
                    // Default postStop runs commands once more before cancellation.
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
            val stopFailure = attemptCleanup(failure) { safeStop() }
            if (failure == null && stopFailure != null) throw stopFailure
        }
    }

    override fun onInit() {
        telemetry = JoinedTelemetry(
            timedTelemetry(telemetry, LoopStage.DS_TELEMETRY_UPDATE),
            timedTelemetry(PanelsTelemetry.ftcTelemetry, LoopStage.PANELS_TELEMETRY_UPDATE)
        )
        // Frames are selected every 50 ms before I/O. Give both delegates
        // headroom for variable time between selection and transmission.
        telemetry.setMsTransmissionInterval(25)
        drive = DriveSubsystem(hardwareMap)
        driveMotors = listOf("driveFL", "driveFR", "driveBL", "driveBR")
            .map { hardwareMap.get(DcMotor::class.java, it) }
        intake = IntakeSubsystem(hardwareMap)
        shooter = ShooterSubsystem(hardwareMap)
        shooter.loopProfiler = profiler
        drive.enablePhasedIo()
        intake.enablePhasedIo()
        shooter.enablePhasedIo()
        // One physical localizer, using exactly the Pedro calibration used before this refactor.
        pinpoint = Constants.createPinpointLocalizer(hardwareMap)
        val headingFollower=Constants.create(
            snapshotLocalizer, BufferedMecanum { powers, threshold -> drive.requestWheelPowers(powers, threshold) })
        shootingDriveHold = ShootingDriveHold(headingFollower)
        hiveHeadingLock = PedroHiveHeadingLock(headingFollower)
        val hubs = hardwareMap.getAll(LynxModule::class.java)
        bulkCaching.enableManual(hubs)
        val shooter1 = hardwareMap.get(DcMotor::class.java, "shooter1")
        val shooter2 = hardwareMap.get(DcMotor::class.java, "shooter2")
        bulkInputReader = BulkInputReader(hubs, listOf(shooter1), driveMotors + listOf(shooter1, shooter2))
        hardwareFrame = HardwareFrame(::readInputs, ::writeOutputs)
        addComponents(SubsystemComponent(drive, intake, shooter))
        shooter.startVoltagePolling()
        diagnostics.initFieldPlot()
        hardwareMap.tryGet(Limelight3A::class.java, "limelight")?.let { camera ->
            hiveVision = SnapScriptVision(camera).also { it.start() }
        }
    }

    override fun onStartButtonPressed() {
        shooter.startBlockerControl()
        manualHiveTakeover=false
        hiveAutoAim.cancel()
        visionFusion.reset()
        diagnostics.clearFieldPlot()
        loopTiming.reset()
        telemetryRefresh.reset()
        profiler.reset()
        diagnostics.resetTimings()
        profiler.measure(LoopStage.LOCATION_RESET) { pinpoint.setPose(Pose.zero()) }
        LambdaCommand("Driver control")
            .setIsDone { false }
            .setUpdate { updateDrive() }
            .setStop { shootingDriveHold.stop(); drive.stop() }
            .requires(drive)
            .schedule()

        LambdaCommand("Shooter and intake control")
            .setIsDone { false }
            .setUpdate { updateMechanisms() }
            .setStop {
                shooter.setManualBlockerOpen(false)
                shooter.setFlywheelPower(0.0)
                intake.setPower(0.0)
            }
            .requires(shooter, intake)
            .schedule()
    }

    private fun updateDrive() {
        profiler.measure(LoopStage.DRIVE_TOTAL) {
            val wasHiveTracking=hiveAutoAim.enabled
            hiveAutoAim.buttons(g1.dpad_right,g1.dpad_left,g1.right_stick_x.toDouble())
            if(wasHiveTracking && kotlin.math.abs(g1.right_stick_x)>.05) manualHiveTakeover=true
            if(hiveAutoAim.enabled) manualHiveTakeover=false
            if(hiveAutoAim.enabled) rotatingToBlueHive=false
            if (g1.x && !previousXButtonPressed) {
                hiveLocation = location
                blueHiveHeading = null
                rotatingToBlueHive = false
            }
            previousXButtonPressed = g1.x
            // Gamepad 1 Y is reserved for hold-to-run manual shooting.
            if (g2.y && !previousAimButtonPressed) {
                hiveAutoAim.cancel()
                blueHiveHeading = hiveLocation?.let { kotlin.math.atan2(it.yInches - location.yInches, it.xInches - location.xInches) }
                rotatingToBlueHive = blueHiveHeading != null
            }
            previousAimButtonPressed = g2.y
            val manualTurn = g1.right_stick_x.toDouble()
            var turn = manualTurn
            var headingError: Double? = null
            if (kotlin.math.abs(manualTurn) > 0.05) {
                rotatingToBlueHive = false
            } else if (rotatingToBlueHive) {
                val targetHeading = blueHiveHeading
                if (targetHeading == null) {
                    rotatingToBlueHive = false
                } else {
                    headingError = wrapAngle(targetHeading - location.headingRadians)
                    if (kotlin.math.abs(headingError) <= HEADING_TOLERANCE_RADIANS) {
                        rotatingToBlueHive = false
                    } else {
                        val correction = (-TURN_GAIN * headingError)
                            .coerceIn(-MAX_AUTO_TURN, MAX_AUTO_TURN)
                        turn = if (kotlin.math.abs(correction) < MIN_AUTO_TURN)
                            kotlin.math.sign(correction) * MIN_AUTO_TURN else correction
                    }
                }
            }
            hiveAimRequest=hiveAutoAim.request(hiveVisionFrame.packet,visionPoseForAim,location.headingRadians)
            val targetHeading=hiveAimRequest.targetHeading
            if(hiveAutoAim.enabled && targetHeading!=null) {
                val powers=hiveHeadingLock?.calculate(-g1.left_stick_y.toDouble(),g1.left_stick_x.toDouble(),targetHeading)
                // Pedro turn is CCW; the existing drive mixer takes clockwise stick turn.
                turn=powers?.turn()?.let { -it } ?: 0.0
                headingError=hiveAimRequest.error
            }
            val shooting = (g1.right_bumper || g1.y) && !g1.left_bumper
            if(!shooting) manualHiveTakeover=false
            val stationaryShooting=shooting && !hiveAutoAim.enabled && !manualHiveTakeover
            if (shooting && !shootingDriveHold.active) {
                rotatingToBlueHive = false
            }
            val holding = if (stationaryShooting || shootingDriveHold.active) {
                profiler.measure(LoopStage.DRIVE_HOLD) {
                    shootingDriveHold.update(stationaryShooting, snapshotLocalizer.pose())
                }
            } else {
                false
            }
            if (!holding) {
                drive.drive(-g1.left_stick_y.toDouble(), g1.left_stick_x.toDouble(), turn)
            }
            latestHeadingError = headingError
        }
    }

    private fun wrapAngle(angle: Double): Double {
        var wrapped = angle
        while (wrapped > Math.PI) wrapped -= 2.0 * Math.PI
        while (wrapped < -Math.PI) wrapped += 2.0 * Math.PI
        return wrapped
    }

    private companion object {
        val NO_CAMERA_FRAME = SnapVisionFrame(status = "Configure USB camera as limelight")
        const val HEADING_TOLERANCE_RADIANS = 0.035
        const val TURN_GAIN = 0.8
        const val MIN_AUTO_TURN = 0.12
        const val MAX_AUTO_TURN = 0.35
    }

    private fun updateMechanisms() {
        profiler.measure(LoopStage.MECHANISMS_TOTAL) {
            driveIntakeControls.update(g1.left_stick_button)
            profiler.measure(LoopStage.SHOOTER_CONTROL) {
                shooter.setControlMode(shooterMode)
                if (currentShooterPower > 0.0) {
                    shooter.updateShot(currentShooterPower, shooterMode)
                } else {
                    shooter.setFlywheelPower(currentShooterPower)
                }
            }
            val manualBlockerOpen = g1.b || g2.b
            shooter.setManualBlockerOpen(manualBlockerOpen)

            val manualIntakePower = when {
                g1.right_trigger > 0.05 -> g1.right_trigger.toDouble()
                g1.left_trigger > 0.05 -> -g1.left_trigger.toDouble()
                else -> 0.0
            }

            currentIntakePower = FeedControls.intakePower(
                stop = g1.a,
                manualPower = manualIntakePower,
                shooterPower = currentShooterPower,
                preset = 1.0,
                mode = shooterMode,
                feedReady = shooter.feedReady,
                manualBlockerOpen = manualBlockerOpen,
                minimumPower = driveIntakeControls.minimumPower(drive.commandedPowerMagnitude)
            )

            currentIntakePower = blockerFeedDelay.apply(currentIntakePower, shooter.blockerOpen)
            intake.setPower(currentIntakePower)
        }
    }

    override fun onUpdate() {
        computeStartedNanos?.let { profiler.record(LoopStage.COMPUTE, profiler.nanoTime() - it) }
        computeStartedNanos = null
        hardwareFrame?.commit()
        loopTiming.update()
        if (!publishTelemetry) return
        publishTelemetry = false
        profiler.measure(LoopStage.TELEMETRY_BUILD) {
            if (detailedLogging) {
                profiler.measure(LoopStage.DRIVE_TELEMETRY) {
                    diagnostics.addDriveRows(
                        telemetry, location, driveEncoderDeltas, blueHiveHeading, rotatingToBlueHive,
                        hiveAutoAim, hiveAimRequest, latestHeadingError
                    )
                }
                diagnostics.addVisionRows(telemetry, hiveVisionFrame, odometryFieldPose, fusedFieldPose)
                diagnostics.addDetailedOverview(
                    telemetry, shooter, loopTiming, shootingDriveHold.active,
                    currentIntakePower, driveIntakeControls.enabled
                )
                diagnostics.addShooterRows(telemetry, shooter, shooterControls, currentShooterPower, g1, g2)
            } else {
                diagnostics.addLoopInterval(telemetry, loopTiming)
            }
            diagnostics.addTimingRows(telemetry, profiler)
        }
        profiler.measure(LoopStage.TELEMETRY_UPDATE) { telemetry.update() }
        if (detailedLogging) diagnostics.drawField(profiler, odometryFieldPose, hiveVisionFrame, fusedFieldPose)
    }

    private fun updateVisionEstimates() {
        val heading=Math.toRadians(HiveVisionTuning.odometryStartHeadingDegrees)
        val x=location.xInches*.0254; val y=location.yInches*.0254
        odometryFieldPose=RobotPose(HiveVisionTuning.odometryStartXInches*.0254+cos(heading)*x-sin(heading)*y,
            HiveVisionTuning.odometryStartYInches*.0254+sin(heading)*x+cos(heading)*y,
            wrapFieldAngle(heading+location.headingRadians))
        val camera = hiveVision
        if (camera == null) {
            hiveVisionFrame = NO_CAMERA_FRAME
            fusedFieldPose = odometryFieldPose
            visionPoseForAim = null
            return
        }
        val v = camera.read()
        hiveVisionFrame = v
        val timed=if(v.packet!=null && v.captureMillis!=null && v.uncertaintyMillis!=null &&
            v.uncertaintyMillis<=HiveVisionTuning.maxClockUncertaintyMs)
            TimedVisionPose(v.packet.robot,v.captureMillis,v.packet.cameraEntryMillis) else null
        fusedFieldPose=visionFusion.update(SnapScriptBridge.monotonicMillis(),odometryFieldPose,timed,HiveVisionTuning.fusionGain)
        // Include the toggle's frame so heading lock can engage in the same loop.
        visionPoseForAim = if (timed != null && (hiveAutoAim.enabled || g1.dpad_right)) {
            visionFusion.projectVisionToNow(odometryFieldPose, timed)
        } else null
    }

    private fun wrapFieldAngle(angle: Double) = kotlin.math.atan2(sin(angle),cos(angle))

    private fun updateLoggingToggle() {
        val pressed = g1.right_stick_button
        if (pressed && !previousLoggingButton) {
            detailedLogging = !detailedLogging
            // Resume deltas from a fresh baseline after diagnostic reads were skipped.
            previousDriveEncoderPositions = null
            diagnostics.clearFieldPlot()
            telemetryRefresh.reset()
            telemetry.clearAll()
        }
        previousLoggingButton = pressed
    }

    private fun timedTelemetry(delegate: Telemetry, stage: LoopStage): Telemetry =
        object : Telemetry by delegate {
            override fun update(): Boolean = profiler.measure(stage) { delegate.update() }
        }

    internal fun captureControls() {
        g1 = ControlSnapshot.capture(gamepad1)
        g2 = ControlSnapshot.capture(gamepad2)
        updateLoggingToggle()
        publishTelemetry = telemetryRefresh.isDue()
        shooterControls.update(g1.y, g1.dpad_up || g2.dpad_up, g1.dpad_down || g2.dpad_down)
        currentShooterPower = shooterControls.requestedPower(g1.left_bumper, g1.right_bumper)
    }

    private fun readInputs() = profiler.measure(LoopStage.READ_INPUTS) {
        captureControls()
        val includeDiagnostics = publishTelemetry && detailedLogging
        val velocityControl = currentShooterPower > 0.0 && shooterMode == ShooterSubsystem.ControlMode.VELOCITY_LQR
        // Fetch each required hub once, before decoding any cached motor feedback.
        profiler.measure(LoopStage.BULK_READ) { bulkInputReader.read(includeDiagnostics, velocityControl) }
        shooter.beginFrame(readFeedback = velocityControl, includeDiagnostics = includeDiagnostics)
        if (includeDiagnostics) profiler.measure(LoopStage.DRIVE_ENCODERS) { sampleDriveEncoders() }
        profiler.measure(LoopStage.PINPOINT) {
            pinpoint.update()
            snapshotLocalizer.capture(pinpoint.state())
            val pose = snapshotLocalizer.pose()
            location = FieldLocation(pose.x(), pose.y(), pose.heading())
        }
        profiler.measure(LoopStage.VISION_ESTIMATES) { updateVisionEstimates() }
    }

    private fun sampleDriveEncoders() {
        val previous = previousDriveEncoderPositions
        val positions = previous ?: IntArray(driveEncoderDeltas.size)
        for (i in positions.indices) {
            val position = driveMotors[i].currentPosition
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

    /** Try every safe output even if another device throws; never rely on cached equality. */
    private fun safeStop() {
        val actions = listOf<() -> Unit>(
            { CommandManager.cancelAll() },
            { hiveAutoAim.cancel() },
            { hiveVision?.stop() },
            { if (::shooter.isInitialized) shooter.stopVoltagePolling() },
            { if (::shootingDriveHold.isInitialized) shootingDriveHold.stop() },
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
