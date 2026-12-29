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
    private var openedAt: Long? = null
    private var closedAt: Long? = null
    private var betweenTargets = false

    fun remainingSeconds(): Double {
        val elapsed = openedAt?.let { nanoTime() - it } ?: 0L
        return (BLOCKER_TRAVEL_NS - elapsed).coerceIn(0L, BLOCKER_TRAVEL_NS) / 1_000_000_000.0
    }

    fun recordBlockerCommit(open: Boolean?) {
        if (open == null) {
            closedAt = null
            openedAt = null
            betweenTargets = true
        } else if (open) {
            betweenTargets = false
            if (openedAt == null) openedAt = nanoTime()
            closedAt = null
        } else if (openedAt != null || betweenTargets) {
            betweenTargets = false
            openedAt = null
            closedAt = nanoTime()
        }
    }

    fun apply(power: Double, blockerOpen: Boolean, waitForClose: Boolean = false): Double {
        if (!useCommittedState) recordBlockerCommit(blockerOpen)
        if (power <= 0.0) return power
        val now = nanoTime()
        return if (blockerOpen) {
            val opened = openedAt ?: return 0.0
            if (now - opened < BLOCKER_TRAVEL_NS) 0.0 else power
        } else {
            val closed = closedAt
            if (waitForClose && (betweenTargets || openedAt != null || closed != null && now - closed < BLOCKER_TRAVEL_NS))
                0.0 else power
        }
    }

    private companion object { const val BLOCKER_TRAVEL_NS = 200_000_000L }
}
