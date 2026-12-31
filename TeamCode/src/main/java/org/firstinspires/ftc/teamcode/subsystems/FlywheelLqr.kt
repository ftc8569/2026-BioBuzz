package org.firstinspires.ftc.teamcode.subsystems

import kotlin.math.expm1
import kotlin.math.hypot
import kotlin.math.sqrt

/** One measured velocity state. The discrete model is recomputed at the observed loop period. */
internal class FlywheelLqr {
    var feedbackGain = 0.0
        private set

    /** Returns requested volts, or null for an unusable model or sample. */
    fun calculate(rpm: Double, targetRpm: Double, dt: Double, config: FlywheelLqrConfig): Double? {
        feedbackGain = 0.0
        if (!config.valid || !rpm.isFinite() || rpm < 0.0 || !targetRpm.isFinite() ||
            targetRpm < 0.0 || !dt.isFinite() || dt <= 0.0) return null

        val gain = gainAt(dt, config)
        val feedforward = if (targetRpm > 0.0) config.staticVolts + config.kV * targetRpm else 0.0
        val volts = feedforward + gain * (targetRpm - rpm)
        if (!gain.isFinite() || gain < 0.0 || !volts.isFinite()) return null
        feedbackGain = gain
        return volts
    }

    private fun gainAt(dt: Double, config: FlywheelLqrConfig): Double {
        // Exact zero-order hold. expm1 avoids cancellation at short intervals.
        val decay = -expm1(-config.decayRate * dt)
        val a = 1.0 - decay
        val b = decay / config.kV * config.voltageTolerance / config.rpmTolerance
        val b2 = b * b
        if (!b2.isFinite() || b2 <= 0.0) return Double.NaN

        // Normalize both costs to one and take the positive root of
        // b²P² + (1 - a² - b²)P - 1 = 0. Scale extreme inputs with hypot.
        val c = 1.0 - a * a - b2
        val squared = c * c + 4.0 * b2
        val d = if (squared.isFinite() && squared >= java.lang.Double.MIN_NORMAL) sqrt(squared)
            else hypot(c, 2.0 * b)
        val p = if (c >= 0.0) 2.0 / (c + d) else (d - c) / (2.0 * b2)
        if (!p.isFinite() || p <= 0.0) return Double.NaN
        return b * p * a / (1.0 + b2 * p) * config.voltageTolerance / config.rpmTolerance
    }
}
