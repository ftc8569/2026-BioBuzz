package org.firstinspires.ftc.teamcode.teleop.vision

import org.firstinspires.ftc.teamcode.vision.HiveTipState

/** Display only. Never turn a remembered tip into a fresh aim target. */
internal class HiveTipMemory(private val red: Boolean) {
    private var previousAngle: Double? = null
    private var current = HiveTipState.UNKNOWN
    private var last = HiveTipState.UNKNOWN

    fun reset() {
        previousAngle = null
        current = HiveTipState.UNKNOWN
        last = HiveTipState.UNKNOWN
    }

    fun observe(angle: Double?) {
        if (angle == previousAngle) return
        previousAngle = angle
        current = HiveTipState.classify(red, angle)
        if (current == HiveTipState.AUDIENCE_SIDE_DOWN || current == HiveTipState.OPPOSITE_SIDE_DOWN) {
            last = current
        }
    }

    fun label(): String {
        val direction = when (last) {
            HiveTipState.AUDIENCE_SIDE_DOWN -> "audience side down"
            HiveTipState.OPPOSITE_SIDE_DOWN -> "opposite side down"
            else -> "unknown"
        }
        return when (current) {
            HiveTipState.UNKNOWN -> "Not visible | Last: $direction"
            HiveTipState.TRANSITION -> "Between sides | Last: $direction"
            else -> "Live: $direction"
        }
    }
}
