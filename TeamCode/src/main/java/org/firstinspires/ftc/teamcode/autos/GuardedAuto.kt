package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.util.RobotLog
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.BLOCKER_REFERENCE_PROMPT
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.commands.ShootCommand
import org.firstinspires.ftc.teamcode.pedro.Constants
import java.util.function.LongSupplier

/** Common lifecycle for autos that own hardware, guarding each phase after acquiring it. */
abstract class GuardedAuto : OpMode() {
    private val hubs = HubBulkCaching()
    private enum class Stage { INITIALIZING, READY, STARTING, RUNNING, STOPPING, RELEASED }
    private var stage = Stage.INITIALIZING
    private var failure: Throwable? = null
    private var failureMessage: String? = null
    protected var phase: String = "INIT"
    @JvmField protected var follower: Follower? = null
    @JvmField protected var intake: IntakeSubsystem? = null
    @JvmField protected var shooter: ShooterSubsystem? = null
    private var routine: Command? = null
    private var driveMotorNames = emptyArray<String>()
    private val driveMotors = mutableMapOf<String, DcMotor>()
    private var intakeSetupAttempted = false
    private var shooterSetupAttempted = false
    private var pinpoint: GoBildaPinpointDriver? = null
    private var startingPose: Pose? = null
    private var turret: AutoTurret? = null

    protected abstract fun initializeAuto()
    protected abstract fun startAuto()
    protected abstract fun updateAuto()

    /** Closes what a subclass opened besides the follower, intake and shooter. Runs after the motors are stopped. */
    protected open fun releaseAuto() {}

    /** Runs over and over between INIT and START, for checks and telemetry. Must not move anything. */
    protected open fun updateInit() {}

    protected val routineRunning: Boolean get() = routine != null

    // Each iterative auto owns a single root. Keep callbacks inside the guarded OpMode phases.
    protected fun startRoutine(command: Command) {
        check(routine == null)
        routine = command
        command.start()
    }

    protected fun updateRoutine(): Boolean {
        val command = checkNotNull(routine)
        command.update()
        if (!command.isDone) return false
        endRoutine(interrupted = false)
        return true
    }

    private fun endRoutine(interrupted: Boolean) {
        val command = routine
        routine = null
        command?.stop(interrupted)
    }

    protected fun initializeDriveMotors(vararg names: String): List<DcMotor> {
        phase = "INIT drive motors"
        driveMotorNames = arrayOf(*names)
        return names.map { name ->
            hardwareMap.get(DcMotor::class.java, name).also { driveMotors[name] = it }
        }
    }

    @JvmOverloads
    protected fun initializeFollower(pose: Pose, maxSpeedInchesPerSecond: Double = Double.POSITIVE_INFINITY) {
        phase = "INIT Pedro / Pinpoint"
        val config = Constants.drivetrainConfig
        driveMotorNames = arrayOf(config.frontLeftName.get(), config.frontRightName.get(),
            config.backLeftName.get(), config.backRightName.get())
        pinpoint = hardwareMap.get(GoBildaPinpointDriver::class.java, Constants.localizerConfig.name.get())
        follower = Constants.create(hardwareMap, ::requirePinpointReady, maxSpeedInchesPerSecond)
        startingPose = pose
    }

    private fun requirePinpointReady() {
        // Pedro has already read the bulk I²C frame; this getter decodes its cached status.
        val status = pinpoint?.deviceStatus
        check(status == GoBildaPinpointDriver.DeviceStatus.READY) { "Pinpoint status: $status" }
    }

    protected fun updateFollower() {
        phase = "LOOP Pedro / Pinpoint"
        checkNotNull(follower).update()
    }

    protected fun addPoseTelemetry() {
        val drive = checkNotNull(follower)
        telemetry.addData("x") { drive.pose().x() }
        telemetry.addData("y") { drive.pose().y() }
        telemetry.addData("heading (deg)") { Math.toDegrees(drive.pose().heading()) }
    }

    protected fun initializeIntake() {
        phase = "INIT intake"
        intakeSetupAttempted = true
        intake = IntakeSubsystem(hardwareMap)
    }

    protected fun initializeShooter(clock: LongSupplier) {
        phase = "INIT shooter"
        shooterSetupAttempted = true
        shooter = ShooterSubsystem(hardwareMap, clock::getAsLong)
        phase = "INIT turret"
        turret = TurretHardware.find(hardwareMap)?.let { AutoTurret(it) { clock.asLong / 1_000_000 } }
        turret?.stop()
    }

    protected fun autoShot(
        clock: LongSupplier, onTimeout: Runnable, profile: ShootCommand.Profile,
        aimDegrees: Double, shotPose: Pose
    ): ShootCommand = ShootCommand(
        checkNotNull(follower), checkNotNull(shooter), checkNotNull(intake),
        nanoTime = clock::getAsLong, onTimeout = onTimeout, profile = profile,
        aimReady = { turret?.aim(aimDegrees, shotPose, checkNotNull(follower).pose()) == true },
        stopAim = { turret?.stop() }
    )

    protected fun enableManualCaching() {
        phase = "INIT hub bulk cache"
        hubs.enableManual(hardwareMap.getAll(LynxModule::class.java))
    }

    final override fun init() {
        if (stage != Stage.INITIALIZING) return
        guarded("INIT") {
            initializeAuto()
            if (stage == Stage.INITIALIZING) stage = Stage.READY
        }
    }

    final override fun init_loop() {
        failureMessage?.let(::displayFailure)
        if (stage != Stage.READY) return
        guarded("INIT blocker reference") {
            shooter?.let {
                it.sampleBlockerReference(gamepad2?.y == true)
                telemetry.addData("Blocker reference", if (it.blockerReferenced) "Closed confirmed" else BLOCKER_REFERENCE_PROMPT)
                updateInit()
                telemetry.update()
            }
        }
    }

    final override fun start() {
        if (stage != Stage.READY) return
        stage = Stage.STARTING
        guarded("START") {
            startingPose?.let {
                phase = "START Pedro / Pinpoint"
                pinpoint?.update()
                requirePinpointReady()
                checkNotNull(follower).setPose(it)
            }
            startAuto()
            if (stage == Stage.STARTING) stage = Stage.RUNNING
        }
    }

    final override fun loop() {
        if (stage != Stage.RUNNING) return
        guarded("LOOP hub bulk cache") {
            hubs.clear()
            phase = "LOOP routine"
            updateAuto()
            shooter?.commitBlocker()
        }
    }

    final override fun stop() {
        shutdown(null)?.let { recordFailure(it, "STOP") }
    }

    private fun stopShot() {
        var error = attemptCleanup(null) { intake?.forceStop() }
        error = attemptCleanup(error) { shooter?.forceStop() }
        error?.let { throw it }
    }

    private fun shutdown(cause: Throwable?): Throwable? {
        if (stage == Stage.RELEASED) return cause
        stage = Stage.STOPPING
        shooter?.cancelBlockerMotion()
        var cleanup = attemptCleanup(null) { endRoutine(interrupted = true) }
        cleanup = attemptCleanup(cleanup) { shooter?.stopVoltagePolling() }
        cleanup = attemptCleanup(cleanup, ::stopShot)
        cleanup = attemptCleanup(cleanup) { turret?.stop() }
        cleanup = attemptCleanup(cleanup) { follower?.stop() }
        cleanup = attemptCleanup(cleanup) { follower?.drivetrain?.stop() }
        // Pedro's cache can report zero even if the corresponding hardware write failed.
        cleanup = stopMotors(cleanup, *driveMotorNames)
        if (intakeSetupAttempted && intake == null) cleanup = stopMotors(cleanup, "intake1", "intake2")
        if (shooterSetupAttempted && shooter == null) cleanup = stopMotors(cleanup, "shooter1", "shooter2")
        cleanup = attemptCleanup(cleanup, ::releaseAuto)
        cleanup = attemptCleanup(cleanup, hubs::restore)
        if (cleanup == null) stage = Stage.RELEASED
        return when {
            cleanup == null -> cause
            cause == null -> cleanup
            else -> attemptCleanup(cause) { throw cleanup }
        }
    }

    private fun stopMotors(cause: Throwable?, vararg names: String): Throwable? {
        var failure = cause
        for (name in names) failure = attemptCleanup(failure) {
            (driveMotors[name] ?: hardwareMap.tryGet(DcMotor::class.java, name))?.power = 0.0
        }
        return failure
    }

    private inline fun guarded(stage: String, action: () -> Unit) {
        phase = stage
        val error = attemptCleanup(null, action) ?: return
        val failedPhase = phase
        recordFailure(checkNotNull(shutdown(error)), failedPhase)
    }

    private fun recordFailure(error: Throwable, stage: String) {
        if (failure == null) {
            failure = error
            failureMessage = "$stage: ${error.javaClass.simpleName}: ${error.message}"
        } else if (error !== failure) {
            failure?.addSuppressed(error)
        }
        val message = checkNotNull(failureMessage)
        attemptCleanup(null) { RobotLog.ee("BioBuzzAuto", failure, message) }
        displayFailure(message)
    }

    private fun displayFailure(message: String) {
        val error = attemptCleanup(null) {
            telemetry.addData("Auto stage", "FAILED")
            telemetry.addData("Auto error", message as Any)
            telemetry.update()
        }
        if (error != null) attemptCleanup(null) {
            RobotLog.ee("BioBuzzAuto", error, "Unable to display auto failure")
        }
    }
}
