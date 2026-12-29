package org.firstinspires.ftc.teamcode.teleop.controls

import kotlin.math.abs

internal data class TurretCalibration(
    val ticksPerTurn: Double,
    val encoderSign: Int,
    val minDegrees: Double,
    val maxDegrees: Double
) {
    val valid: Boolean
        get() = ticksPerTurn.isFinite() && ticksPerTurn > 0 &&
            (encoderSign == 1 || encoderSign == -1) &&
            minDegrees in -180.0..-5.0 && maxDegrees in 5.0..180.0
}

/** Relative turret angle. Never asks a bounded mechanism to wrap across its travel limits. */
internal class TurretControl(private val nowMs: () -> Long = { System.nanoTime() / 1_000_000 }) {
    private var centerTicks: Int? = null
    var ready = false
        private set
    var faulted = false
        private set
    private var motionStarted = 0L
    private var motionAngle = 0.0
    private var direction = 0

    fun center(ticks: Int) {
        centerTicks = ticks
        ready = false
        faulted = false
        direction = 0
    }

    fun angle(ticks: Int, calibration: TurretCalibration): Double? =
        centerTicks?.takeIf { calibration.valid }?.let {
            (ticks.toLong() - it) * calibration.encoderSign * 360.0 / calibration.ticksPerTurn
        }?.takeIf { it.isFinite() }

    fun jog(ticks: Int, direction: Int, calibration: TurretCalibration): Double {
        val angle = angle(ticks, calibration) ?: return 0.0
        if (faulted) return 0.0
        return when {
            direction < 0 && angle > calibration.minDegrees -> -0.12
            direction > 0 && angle < calibration.maxDegrees -> 0.12
            else -> 0.0
        }
    }

    fun track(ticks: Int, targetDegrees: Double?, calibration: TurretCalibration): Double {
        ready = false
        val angle = angle(ticks, calibration) ?: return 0.0
        if (faulted || targetDegrees == null || targetDegrees !in calibration.minDegrees..calibration.maxDegrees ||
            angle !in calibration.minDegrees..calibration.maxDegrees) {
            direction = 0
            return 0.0
        }

        val error = targetDegrees - angle
        ready = abs(error) <= 2.0
        if (ready) {
            direction = 0
            return 0.0
        }

        val sign = if (error > 0) 1 else -1
        val now = nowMs()
        if (sign != direction || (angle - motionAngle) * sign >= 0.75) {
            direction = sign
            motionStarted = now
            motionAngle = angle
        } else if (now - motionStarted >= 400) {
            faulted = true
            return 0.0
        }
        return sign * (abs(error) * 0.015).coerceIn(0.08, 0.25)
    }
}
