package org.firstinspires.ftc.teamcode.diagnostics

/** Publish telemetry at a fixed display rate without formatting or publishing on every PID tick. */
class TelemetryRefresh @JvmOverloads constructor(
    private val nanoTime: () -> Long = System::nanoTime
) {
    private var lastRefresh: Long? = null

    /** Minimum time between published frames. 50 ms (20 Hz) by default. */
    var periodNanos: Long = DETAILED_PERIOD_NANOS

    fun reset() { lastRefresh = null }

    fun isDue(): Boolean {
        val now = nanoTime()
        val previous = lastRefresh
        if (previous != null && now - previous < periodNanos) return false
        lastRefresh = now
        return true
    }

    companion object {
        /** 20 Hz for tuning, when Panels graphs and the field plot need detail. */
        const val DETAILED_PERIOD_NANOS = 50_000_000L
        /** 10 Hz for matches: drivers only read a few rows. */
        const val MATCH_PERIOD_NANOS = 100_000_000L
    }
}
