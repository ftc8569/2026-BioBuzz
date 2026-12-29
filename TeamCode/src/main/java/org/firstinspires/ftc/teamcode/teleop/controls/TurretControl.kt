package org.firstinspires.ftc.teamcode.teleop.controls

import kotlin.math.abs

internal data class TurretCalibration(
    val ticksPerTurn: Double,
    val encoderSign: Int,
    val minDegrees: Double,
    val maxDegrees: Double
) {
    val valid = ticksPerTurn.isFinite() && ticksPerTurn > 0 &&
        (encoderSign == 1 || encoderSign == -1) &&
        minDegrees in -180.0..-5.0 && maxDegrees in 5.0..180.0

    fun reachable(angle: Double) = angle >= minDegrees && angle <= maxDegrees
}

/** Bounded travel with a motion watchdog that latches until the operator recenters. */
internal class TurretControl(private val nowMs: () -> Long = { System.nanoTime() / 1_000_000 }) {
    private var centered = false
    private var centerTicks = 0
    private var motionStarted = 0L
    private var motionAngle = 0.0
    private var direction = 0

    var ready = false
        private set
    var faulted = false
        private set

    fun center(ticks: Int) {
        centerTicks = ticks
        centered = true
        ready = false
        faulted = false
        direction = 0
    }

    private fun degrees(ticks: Int, calibration: TurretCalibration): Double {
        if (!centered || !calibration.valid) return Double.NaN
        return (ticks.toLong() - centerTicks) * calibration.encoderSign * 360.0 / calibration.ticksPerTurn
    }

    fun angle(ticks: Int, calibration: TurretCalibration): Double? =
        degrees(ticks, calibration).takeIf { it.isFinite() }

    fun jog(ticks: Int, direction: Int, calibration: TurretCalibration): Double {
        val current = degrees(ticks, calibration)
        return when {
            faulted || !current.isFinite() -> 0.0
            direction < 0 && current > calibration.minDegrees -> -0.12
            direction > 0 && current < calibration.maxDegrees -> 0.12
            else -> 0.0
        }
    }

    fun track(ticks: Int, targetDegrees: Double?, calibration: TurretCalibration): Double {
        ready = false
        val current = degrees(ticks, calibration)
        if (!current.isFinite()) return 0.0
        if (faulted || targetDegrees == null || !calibration.reachable(targetDegrees) || !calibration.reachable(current)) {
            direction = 0
            return 0.0
        }
        val error = targetDegrees - current
        val distance = abs(error)
        ready = distance <= 2.0
        if (ready) {
            direction = 0
            return 0.0
        }
        val sign = if (error > 0) 1 else -1
        if (stalled(sign, current, nowMs())) return 0.0
        return sign * (distance * 0.015).coerceIn(0.08, 0.25)
    }

    private fun stalled(sign: Int, current: Double, now: Long): Boolean {
        if (sign != direction || (current - motionAngle) * sign >= 0.75) {
            direction = sign
            motionStarted = now
            motionAngle = current
        } else if (now - motionStarted >= 400) {
            faulted = true
        }
        return faulted
    }
}
