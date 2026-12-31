package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.hardware.BulkPorts
import org.firstinspires.ftc.teamcode.hardware.HubFrame
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.VoltageSensor
import dev.nextftc.core.subsystems.Subsystem
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.firstinspires.ftc.teamcode.hardware.MotorOutputs
import org.firstinspires.ftc.teamcode.hardware.outputWrites
import org.firstinspires.ftc.teamcode.hardware.positionalServo
import kotlin.math.abs

class ShooterSubsystem(
    hardwareMap: HardwareMap,
    private val nanoTime: () -> Long = System::nanoTime
) : Subsystem {
    enum class ControlMode {
        MANUAL_POWER, VELOCITY_LQR,
        /** Source compatibility for older autonomous callers; uses the LQR controller. */
        @Deprecated("Use VELOCITY_LQR") VELOCITY_PID
    }

    private val shooter1 = hardwareMap.get(DcMotorEx::class.java, "shooter1")
    internal val primaryEncoder = hardwareMap.get(DcMotorEx::class.java, PRIMARY_ENCODER_PORT)
    private val shooter2 = hardwareMap.get(DcMotorEx::class.java, "shooter2")
    internal val batteryVoltage = BatteryVoltageMonitor(hardwareMap.getAll(VoltageSensor::class.java))
    internal var loopProfiler: LoopProfiler? = null
        set(value) {
            field = value
            batteryVoltage.profiler = value
        }
    private val blocker = hardwareMap.positionalServo("blocker", nanoTime)
    internal val blockerReferenced: Boolean get() = blocker.referenced
    internal val blockerOpenIssued: Boolean get() = blocker.lastIssued == BLOCKER_OPEN
    internal val blockerClosedIssued: Boolean get() = blocker.lastIssued == BLOCKER_CLOSED

    internal fun sampleBlockerReference(pressed: Boolean) = blocker.confirmOnPress(pressed, BLOCKER_CLOSED)

    internal fun cancelBlockerMotion() {
        blockerControlStarted = false
        blocker.cancel()
    }

    internal fun commitBlocker() {
        if (blockerControlStarted) timed(LoopStage.BLOCKER_OUTPUT) { blocker.update(desiredBlockerPosition) }
    }

    internal val flywheels = listOf(shooter1, shooter2)
    private var phasedIo = false
    internal var frameBatterySample = batteryVoltage.sample
        private set
    private val voltage: Double get() = if (phasedIo) frameBatterySample.volts else batteryVoltage.voltage
    private val control = FlywheelControl()
    private val outputs = MotorOutputs(flywheels)
    private var desiredPower = 0.0
    private var desiredBlockerPosition = BLOCKER_CLOSED
    private var blockerControlStarted = false

    /** TeleOp alone opts in; autonomous keeps the same immediate controller API. */
    internal fun enablePhasedIo() {
        phasedIo = true
        forceStop()
    }

    /** TeleOp commands the closed endpoint directly. Autos and diagnostics still require confirmation. */
    internal fun startTeleOpBlocker() {
        control.useTeleOpSpeedTolerance = true
        blocker.confirmPosition(BLOCKER_CLOSED)
        startBlockerControl()
    }

    /** The rebuilt flywheels' reading wanders by more than the autos' 1% window at a steady speed. */
    internal fun useTeleOpSpeedTolerance(extraRpm: Double = 0.0) {
        control.useTeleOpSpeedTolerance = true
        control.extraSpeedTolerance = extraRpm
    }

    /** Leave the servo untouched during INIT; close it when the OpMode starts. */
    fun startBlockerControl() {
        if (blockerControlStarted) return
        control.reset()
        blockerControlStarted = true
        updateBlocker()
        if (phasedIo) commitOutputs()
    }

    private lateinit var primaryPort: BulkPorts.Port
    private lateinit var secondaryPort: BulkPorts.Port
    private var feedbackFrame: HubFrame? = null
    private var regulatedFrame: HubFrame? = null

    internal fun bind(lookup: BulkPorts) {
        primaryPort = lookup.motor(primaryEncoder)
        secondaryPort = lookup.motor(shooter2)
    }

    internal fun beginFrame(readFeedback: Boolean = true, includeDiagnostics: Boolean = true, frame: HubFrame? = null) {
        feedbackFrame = frame
        frameBatterySample = batteryVoltage.sample
        if (readFeedback || includeDiagnostics) sampleSpeeds(includeDiagnostics)
    }

    internal fun commitOutputs(force: Boolean = false) {
        // Try both flywheels and, after Start, the blocker even after a device failure.
        outputWrites(force, 2) { group ->
            if (group == 0) timed(LoopStage.SHOOTER_OUTPUT) {
                outputs.requestAll(desiredPower)
                outputs.commit(force)
            } else commitBlocker()
        }
    }

    internal fun forceStop() {
        control.reset()
        blockerOpen = false
        desiredPower = 0.0
        desiredBlockerPosition = BLOCKER_CLOSED
        commitOutputs(force = true)
    }

    // Counts per shaft revolution: the confirmed 1:1 goBILDA profile uses 28.
    val configuredTicksPerRev1 = shooter1.motorType.ticksPerRev
    val configuredTicksPerRev2 = shooter2.motorType.ticksPerRev
    val configuredMaxTicksPerSecond1 = shooter1.motorType.achieveableMaxTicksPerSecond
    val configuredMaxTicksPerSecond2 = shooter2.motorType.achieveableMaxTicksPerSecond
    val rpmConfigurationValid: Boolean get() =
        configuredTicksPerRev1.isFinite() && configuredTicksPerRev1 > 0.0

    var measuredTicksPerSecond1 = 0.0
        private set
    var measuredTicksPerSecond2 = 0.0
        private set
    var measuredRpm1 = 0.0
        private set
    var measuredRpm2 = 0.0
        private set
    val targetRpm: Double get() = control.targetRpm
    val targetTicksPerSecond1: Double get() =
        if (rpmConfigurationValid) targetRpm * SHOOTER_ENCODER_TICKS_PER_REV / 60.0 else 0.0
    val targetTicksPerSecond2: Double get() =
        if (configuredTicksPerRev2.isFinite() && configuredTicksPerRev2 > 0.0)
            targetRpm * configuredTicksPerRev2 / 60.0 else 0.0
    var encoderPosition1 = 0
        private set
    var encoderPosition2 = 0
        private set
    val flywheelPower1: Double get() = desiredPower
    val flywheelPower2: Double get() = desiredPower
    val blockerCommandedPosition: Double get() = desiredBlockerPosition
    var blockerOpen = false
        private set
    var blockerStatus = "Shooter off"
        private set
    val atSpeed: Boolean get() = control.atSpeed
    val feedReady: Boolean get() = control.feedReady
    val feedReadiness: String get() = control.feedReadiness
    var controlMode = ControlMode.VELOCITY_LQR
        private set
    val speedStatus: String get() = control.speedStatus

    private var blockerPermitted = true
    internal var trimGain: Double
        get() = control.trimGain
        set(value) { control.trimGain = value }
    internal val trimVolts: Double get() = control.trimVolts
    internal val appliedFlywheelVolts: Double get() = desiredPower * voltage
    val lqrIntervalMs: Double get() = control.intervalMs
    val lqrFrequencyHz: Double get() = if (lqrIntervalMs > 0.0) 1000.0 / lqrIntervalMs else 0.0
    internal var diagnosticModel: FlywheelLqrConfig?
        get() = control.diagnosticModel
        set(value) { control.diagnosticModel = value }
    val lqrFeedbackGain: Double get() = control.feedbackGain
    val lqrRequestedVolts: Double get() = control.requestedVolts
    val lqrModelRead: String get() = control.modelRead

    companion object {
        // Installed 1:1 goBILDA shooter encoder; a geared Hub profile must not scale feedback.
        const val SHOOTER_ENCODER_TICKS_PER_REV = 28.0
        // Application reference for preset -> RPM, not the motor's rated 6000 RPM.
        const val MAX_MOTOR_RPM = 4500.0
        const val DEFAULT_SHOOTER_PRESET = 0.720
        private const val NOMINAL_VOLTAGE = 12.0
        internal const val PRIMARY_ENCODER_PORT = "driveFL"
        internal const val BLOCKER_OPEN = 0.92
        internal const val BLOCKER_CLOSED = 0.0
    }

    init {
        flywheels.forEachIndexed { index, motor ->
            motor.direction = if (index == 0) DcMotorSimple.Direction.FORWARD else DcMotorSimple.Direction.REVERSE
            motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
            // The software commands voltage through motor power.
            motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            motor.power = 0.0
        }
        updateBlocker()
    }

    fun startVoltagePolling() = batteryVoltage.start()

    fun stopVoltagePolling() = batteryVoltage.close()

    /** Also sync the mode while idle, so a stale manual override cannot bypass velocity control. */
    fun setControlMode(mode: ControlMode) {
        val selected = if (mode == ControlMode.MANUAL_POWER) mode else ControlMode.VELOCITY_LQR
        if (selected != controlMode) {
            control.reset()
            controlMode = selected
            applyNormalizedPower(0.0)
            updateBlocker()
        }
    }

    /** The selected fraction sets a fixed RPM target immediately, without learning a speed. */
    fun updateShot(power: Double, mode: ControlMode): Boolean = updateShot(power, mode, null)

    internal fun updateDiagnosticShot(rpm: Double): Boolean =
        updateShot(rpm / MAX_MOTOR_RPM, ControlMode.VELOCITY_LQR, rpm)

    private fun updateShot(power: Double, mode: ControlMode, diagnosticRpm: Double?): Boolean {
        setControlMode(mode)
        val clipped = if (power.isFinite()) power.coerceIn(0.0, 1.0) else 0.0
        if (clipped == 0.0) {
            setFlywheelPower(0.0)
            return false
        }
        readSpeeds()
        val now = nanoTime()
        if (control.requested != clipped) regulatedFrame = null
        control.request(clipped)
        if (controlMode == ControlMode.MANUAL_POWER) {
            applyNormalizedPower(clipped)
            control.manual(measuredRpm1, clipped * MAX_MOTOR_RPM)
        } else {
            // Both motors track the primary encoder and use the same voltage sample.
            val available = voltage
            val frame = feedbackFrame
            val target = diagnosticRpm ?: clipped * MAX_MOTOR_RPM
            // Repeated controller ticks must not integrate the same encoder sample again.
            if (frame == null || frame !== regulatedFrame || control.targetRpm != target) {
                control.regulate(measuredRpm1, target, frame?.started ?: now, available, loopProfiler)
                regulatedFrame = frame
            }
            applyNormalizedPower(control.requestedVolts / NOMINAL_VOLTAGE, available)
        }
        updateBlocker()
        return atSpeed
    }

    internal fun permitBlocker(permit: Boolean) {
        blockerPermitted = permit
        updateBlocker()
    }

    fun setFlywheelPower(power: Double) {
        val clipped = if (power.isFinite()) power.coerceIn(-1.0, 0.0) else 0.0
        applyNormalizedPower(clipped)
        control.idle(clipped < 0.0)
        readSpeeds()
        updateBlocker()
    }

    /** Manual requests and LQR volts/12 express power at 12 V; clamp only after compensation. */
    private fun applyNormalizedPower(power: Double, available: Double = voltage) {
        desiredPower = if (power.isFinite())
            (power * (NOMINAL_VOLTAGE / available)).coerceIn(-1.0, 1.0) else 0.0
        if (!phasedIo) timed(LoopStage.SHOOTER_OUTPUT) { outputs.writeNow(desiredPower) }
    }

    private inline fun <T> timed(stage: LoopStage, block: () -> T): T {
        val timing = loopProfiler ?: return block()
        return timing.measure(stage, block)
    }

    private fun readSpeeds() { if (!phasedIo) sampleSpeeds(includeDiagnostics = true) }

    private fun sampleSpeeds(includeDiagnostics: Boolean) {
        timed(LoopStage.SHOOTER_ENCODERS) {
            measuredTicksPerSecond1 = abs(feedbackFrame?.velocity(primaryPort) ?: primaryEncoder.velocity)
            measuredRpm1 = if (rpmConfigurationValid)
                measuredTicksPerSecond1 * 60.0 / SHOOTER_ENCODER_TICKS_PER_REV else Double.NaN
            if (includeDiagnostics) {
                encoderPosition1 = feedbackFrame?.position(primaryPort) ?: primaryEncoder.currentPosition
                encoderPosition2 = feedbackFrame?.position(secondaryPort) ?: shooter2.currentPosition
                measuredTicksPerSecond2 = abs(feedbackFrame?.velocity(secondaryPort) ?: shooter2.velocity)
                measuredRpm2 = if (configuredTicksPerRev2.isFinite() && configuredTicksPerRev2 > 0.0)
                    measuredTicksPerSecond2 * 60.0 / configuredTicksPerRev2 else Double.NaN
            }
        }
    }

    private fun updateBlocker() {
        blockerOpen = blockerPermitted && feedReady
        blockerStatus = when {
            !blockerPermitted -> "Blocked by automatic feed interlock"
            control.requested > 0.0 -> feedReadiness
            else -> "Shooter off"
        }
        desiredBlockerPosition = if (blockerOpen) BLOCKER_OPEN else BLOCKER_CLOSED
        if (!phasedIo) commitBlocker()
    }
}
