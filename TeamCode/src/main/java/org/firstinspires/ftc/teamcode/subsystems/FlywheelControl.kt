package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import kotlin.math.abs

/** Shot state survives frame boundaries. No hardware access or implicit clock reads. */
internal class FlywheelControl {
    private val lqr = FlywheelLqr()
    private val trim = FlywheelVoltageTrim()
    private var sampled = false
    private var lastUpdate = 0L
    private var previousModel: FlywheelLqrConfig? = null
    var diagnosticModel: FlywheelLqrConfig? = null
    var trimGain = 0.0
    val trimVolts: Double get() = trim.volts

    var requested = 0.0
        private set
    var targetRpm = 0.0
        private set
    var atSpeed = false
        private set
    var feedReady = false
        private set
    var feedReadiness = "Shooter off"
        private set
    var speedStatus = "Off"
        private set
    var intervalMs = 0.0
        private set
    var feedbackGain = 0.0
        private set
    var requestedVolts = 0.0
        private set
    var modelRead = "Not sampled"
        private set

    fun reset() {
        requested = 0.0
        targetRpm = 0.0
        intervalMs = 0.0
        feedReadiness = "Shooter off"
        clearFeedback()
    }

    private fun clearFeedback() {
        trim.reset()
        sampled = false
        feedbackGain = 0.0
        requestedVolts = 0.0
        atSpeed = false
        feedReady = false
    }

    fun idle(reversing: Boolean) {
        reset()
        speedStatus = if (reversing) "Reversing" else "Off"
    }

    /** A new preset also starts a new qualification period, even while the trigger stays held. */
    fun request(power: Double) {
        if (power == requested) return
        reset()
        requested = power
    }

    fun manual(rpm: Double, target: Double) {
        targetRpm = target
        qualify(rpm, target)
        speedStatus = "Voltage-normalized power"
    }

    private fun model(target: Double): FlywheelLqrConfig {
        val current = diagnosticModel ?: flywheelConfigForTarget(target, previousModel)
        if (current !== previousModel) {
            trim.reset()
            previousModel = current
            modelRead = "kV=${current.kV}, kA=${current.kA}, offset=${current.staticVolts} V, RPM cost=${current.rpmTolerance}, V cost=${current.voltageTolerance}"
        }
        return current
    }

    fun regulate(rpm: Double, target: Double, now: Long, available: Double, profiler: LoopProfiler?) {
        targetRpm = target
        val model = model(target)
        val elapsed = if (sampled) (now - lastUpdate).coerceAtLeast(0L) else 0L
        lastUpdate = now
        sampled = true
        intervalMs = elapsed / 1_000_000.0
        val dt = if (elapsed > 0L) elapsed / 1_000_000_000.0 else ShooterLqrTuning.NOMINAL_PERIOD_SECONDS
        val base = if (profiler == null) lqr.calculate(rpm, target, dt, model)
            else profiler.measure(LoopStage.SHOOTER_LQR) { lqr.calculate(rpm, target, dt, model) }
        if (base == null) {
            clearFeedback()
            speedStatus = "LQR disabled: invalid model, weights, or RPM feedback"
            feedReadiness = "LQR disabled - feeding blocked"
            return
        }

        val error = target - rpm
        feedbackGain = lqr.feedbackGain
        requestedVolts = trim.apply(base, error, dt, available, trimGain).coerceAtLeast(0.0)
        qualify(rpm, target)
        speedStatus = if (atSpeed) "LQR holding target RPM" else "LQR reaching target RPM"
    }

    var useTeleOpSpeedTolerance = false
    /** RPM added to the window, for an auto that would otherwise keep its balls. */
    var extraSpeedTolerance = 0.0

    private fun qualify(rpm: Double, target: Double) {
        // Unloaded 800 RPM trials reported samples from 771 to 857 RPM at speed.
        val tolerance = if (useTeleOpSpeedTolerance) minOf(60.0, target * 0.075) else target * 0.01
        atSpeed = target > 0.0 && abs(target - rpm) <= tolerance + extraSpeedTolerance
        // A ball can slow the flywheel. Keep feeding until release, reset or invalid feedback.
        feedReady = rpm.isFinite() && (feedReady || atSpeed)
        feedReadiness = if (feedReady) "Feeding latched: target speed reached" else "Waiting for flywheel 1 RPM"
    }
}
