package org.firstinspires.ftc.teamcode.commands

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode

/** Resolve feeding every loop; a trigger cannot bypass RPM readiness in LQR shooting. */
internal object FeedControls {
    fun intakePower(stop: Boolean, manualPower: Double, shooterPower: Double,
                    preset: Double, mode: ControlMode, feedReady: Boolean,
                    manualBlockerOpen: Boolean, minimumPower: Double = 0.0): Double {
        if (stop) return 0.0
        val manual = if (manualPower.isFinite()) manualPower.coerceIn(-1.0, 1.0) else 0.0
        // Reverse remains available to clear a jam.
        if (manual < 0.0) return manual
        val minimum = if (minimumPower.isFinite()) minimumPower.coerceIn(0.0, 1.0) else 0.0
        if (shooterPower > 0.0) {
            val canFeed = feedReady ||
                (mode == ControlMode.MANUAL_POWER && manualBlockerOpen)
            if (!canFeed) return 0.0
            return maxOf(minimum, if (manual > 0.0) manual else preset.coerceIn(0.0, 1.0))
        }
        // Ordinary collection is available with the shooter off.
        return maxOf(manual, minimum)
    }
}

/** Allow the blocker 200 ms to open before applying forward intake power. */
internal class BlockerFeedDelay(
    private val useCommittedState: Boolean = false,
    private val nanoTime: () -> Long = System::nanoTime
) {
    private enum class Position { INITIAL, BETWEEN, OPEN, CLOSED }
    private var position = Position.INITIAL
    private var issuedAt = 0L

    fun remainingSeconds(): Double {
        if (position != Position.OPEN) return TRAVEL_NS / 1e9
        val elapsed = (nanoTime() - issuedAt).coerceIn(0L, TRAVEL_NS)
        return (TRAVEL_NS - elapsed) / 1e9
    }

    fun recordBlockerCommit(open: Boolean?) {
        // The initial closed position was physically confirmed in INIT.
        if (open == null) {
            position = Position.BETWEEN
            return
        }
        val next = if (open) Position.OPEN else Position.CLOSED
        if (position == next || (!open && position == Position.INITIAL)) return
        issuedAt = nanoTime()
        position = next
    }

    fun apply(power: Double, blockerOpen: Boolean, waitForClose: Boolean = false): Double {
        if (!useCommittedState) recordBlockerCommit(blockerOpen)
        if (!power.isFinite()) return 0.0
        if (power <= 0.0) return power
        if (!blockerOpen && (!waitForClose || position == Position.INITIAL)) return power
        val expected = if (blockerOpen) Position.OPEN else Position.CLOSED
        return if (position == expected && nanoTime() - issuedAt >= TRAVEL_NS) power else 0.0
    }

    private companion object { const val TRAVEL_NS = 200_000_000L }
}
