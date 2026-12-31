package org.firstinspires.ftc.teamcode.teleop.controls

import kotlin.math.abs
import kotlin.math.ceil

// A nominal 90° command measured about 89° at the turret.
internal const val TURRET_TRAVEL = 416.7 * 89.0 / 90.0
internal const val TURRET_LIMIT = 90.0

internal data class TurretCalibration(
    val minDegrees: Double = -TURRET_LIMIT,
    val maxDegrees: Double = TURRET_LIMIT,
    val fullTravelMillis: Long = 1000L
) {
    val valid = minDegrees in -TURRET_LIMIT..0.0 && maxDegrees in 0.0..TURRET_LIMIT &&
        minDegrees < maxDegrees && fullTravelMillis in 1..60_000

    fun position(angle: Double): Double? =
        if (valid && angle in minDegrees..maxDegrees) 0.5 + angle / TURRET_TRAVEL else null
}

/** Only successful writes advance the estimate. No shaft feedback is available. */
internal class TurretControl(private val calibration: TurretCalibration) {
    var lastPosition: Double? = null
        private set
    var settledAt = 0L
        private set

    // Normalize equivalent camera bearings before checking travel.
    fun bearing(degrees: Double): Double {
        val alternate = if (degrees < 0) degrees + 360.0 else degrees - 360.0
        val lastDegrees = ((lastPosition ?: 0.5) - 0.5) * TURRET_TRAVEL
        return if (calibration.position(alternate) != null &&
            (calibration.position(degrees) == null || abs(alternate - lastDegrees) < abs(degrees - lastDegrees))
        ) alternate else degrees
    }

    fun target(degrees: Double?, tolerance: Double = 2.0): Double? {
        val position = calibration.position(degrees ?: return null) ?: return null
        val last = lastPosition ?: return position
        // Ignore small tracking corrections to avoid constantly restarting the localization delay.
        return if (degrees != calibration.minDegrees && degrees != calibration.maxDegrees &&
            abs(position - last) * TURRET_TRAVEL <= tolerance) last else position
    }

    fun ready(position: Double?, now: Long) = position != null && position == lastPosition && now >= settledAt

    fun committed(position: Double, now: Long): Long {
        val previous = lastPosition
        if (previous == position) return 0
        // With an unknown startup position budget the farther endpoint. A retarget must
        // account for travel still in progress, bounded by one full stroke.
        val distance = if (previous == null) maxOf(position, 1.0 - position) else abs(position - previous)
        val pending = if (previous == null) 0L else (settledAt - now).coerceAtLeast(0)
        val delay = minOf(calibration.fullTravelMillis, pending + ceil(distance * calibration.fullTravelMillis).toLong())
        lastPosition = position
        settledAt = now + delay
        return delay
    }

    fun reset() {
        lastPosition = null
        settledAt = 0L
    }
}
