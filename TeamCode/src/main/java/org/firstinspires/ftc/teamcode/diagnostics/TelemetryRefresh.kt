package org.firstinspires.ftc.teamcode.diagnostics

/** Publish telemetry at a fixed display rate without formatting or publishing on every PID tick. */
class TelemetryRefresh @JvmOverloads constructor(
    private val nanoTime: () -> Long = System::nanoTime
) {
    private var lastRefresh = 0L
    private var published = false

    /** Minimum time between published frames. 50 ms (20 Hz) by default. */
    var periodNanos: Long = DETAILED_PERIOD_NANOS

    private var lastField = 0L
    private var plotted = false

    fun reset() {
        published = false
        plotted = false
    }

    /** Put the 5 Hz canvas between 10 Hz status frames. Drop missed slots. */
    internal fun fieldDue(): Boolean {
        val now = nanoTime()
        if (!published || now - lastRefresh !in TELEOP_DETAIL_NANOS / 2 until TELEOP_DETAIL_NANOS) return false
        if (plotted && now - lastField < MATCH_PERIOD_NANOS) return false
        lastField = now
        plotted = true
        return true
    }

    fun isDue(): Boolean {
        val now = nanoTime()
        if (published && now - lastRefresh < periodNanos) return false
        published = true
        lastRefresh = now
        return true
    }

    companion object {
        const val TELEOP_DETAIL_NANOS = 100_000_000L
        /** Standalone diagnostic modes retain their 20 Hz sample display. */
        const val DETAILED_PERIOD_NANOS = 50_000_000L
        /** 5 Hz for match status on the Driver Station. */
        const val MATCH_PERIOD_NANOS = 200_000_000L
    }
}
