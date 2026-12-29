package org.firstinspires.ftc.teamcode.diagnostics

/** Limit display work independently of the control loop. */
class TelemetryRefresh @JvmOverloads constructor(
    private val intervalNanos: Long = 50_000_000L,
    private val nanoTime: () -> Long = System::nanoTime
) {
    private var lastRefresh: Long? = null

    fun reset() { lastRefresh = null }

    fun isDue(): Boolean {
        val now = nanoTime()
        val previous = lastRefresh
        if (previous != null && now - previous < intervalNanos) return false
        lastRefresh = now
        return true
    }
}
