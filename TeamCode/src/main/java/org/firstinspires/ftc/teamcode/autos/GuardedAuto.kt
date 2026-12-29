package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.util.RobotLog
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.pedro.Constants
import java.util.function.LongSupplier

/** Common lifecycle for autos that own hardware, guarding each phase after acquiring it. */
abstract class GuardedAuto : OpMode() {
    private val hubs = HubBulkCaching()
    private var ready = false
    private var running = false
    private var released = false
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

    protected fun initializeFollower(pose: Pose) {
        phase = "INIT Pedro / Pinpoint"
        val config = Constants.drivetrainConfig
        driveMotorNames = arrayOf(config.frontLeftName.get(), config.frontRightName.get(),
            config.backLeftName.get(), config.backRightName.get())
        follower = Constants.create(hardwareMap)
        checkNotNull(follower).setPose(pose)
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
    }

    protected fun enableManualCaching() {
        phase = "INIT hub bulk cache"
        hubs.enableManual(hardwareMap.getAll(LynxModule::class.java))
    }

    final override fun init() {
        guarded("INIT") {
            initializeAuto()
            ready = true
        }
    }

    final override fun init_loop() {
        failureMessage?.let(::displayFailure)
        if (!ready) return
        // Only a look at the robot before START: a failure here must not cost the autonomous.
        attemptCleanup(null, ::updateInit)?.let { error ->
            attemptCleanup(null) { RobotLog.ee("BioBuzzAuto", error, "INIT loop") }
        }
    }

    final override fun start() {
        if (!ready) return
        ready = false
        guarded("START") {
            startAuto()
            running = true
        }
    }

    final override fun loop() {
        if (!running) return
        guarded("LOOP hub bulk cache") {
            hubs.clear()
            phase = "LOOP routine"
            updateAuto()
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
        running = false
        ready = false
        if (released) return cause
        var cleanup = attemptCleanup(null) { endRoutine(interrupted = true) }
        cleanup = attemptCleanup(cleanup) { shooter?.stopVoltagePolling() }
        cleanup = attemptCleanup(cleanup, ::stopShot)
        cleanup = attemptCleanup(cleanup) { follower?.stop() }
        cleanup = attemptCleanup(cleanup) { follower?.drivetrain?.stop() }
        // Pedro's cache can report zero even if the corresponding hardware write failed.
        cleanup = stopMotors(cleanup, *driveMotorNames)
        if (intakeSetupAttempted && intake == null) cleanup = stopMotors(cleanup, "intake1", "intake2")
        if (shooterSetupAttempted && shooter == null) cleanup = stopMotors(cleanup, "shooter1", "shooter2")
        cleanup = attemptCleanup(cleanup, ::releaseAuto)
        cleanup = attemptCleanup(cleanup, hubs::restore)
        released = cleanup == null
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
