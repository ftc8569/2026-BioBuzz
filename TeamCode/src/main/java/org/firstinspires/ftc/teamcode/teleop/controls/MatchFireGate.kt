package org.firstinspires.ftc.teamcode.teleop.controls

/** An interlock loss restarts the entire dwell. */
internal class MatchFireGate {
    private var qualifying = false
    private var since = 0L

    fun update(ready: Boolean, nowMs: Long): Boolean {
        if (!qualifying || nowMs < since) since = nowMs
        qualifying = ready
        return ready && nowMs - since >= 100
    }
}

/** One indexed transfer. A request can wait on a servo for many frames before the roller moves. */
internal class FeedPulse {
    private val gate = MatchFireGate()
    private var lastSeen = 0L
    private var started = 0L
    private var duration = 0.0
    var feeding = false
        private set
    var rolling = false
        private set
    var complete = false
        private set
    var available = false
        private set
    var blockerReady = false
        private set

    fun remaining(nowMs: Long, release: Double): Double =
        if (rolling) (duration - (nowMs - started) / 1000.0).coerceAtLeast(0.0) else release

    fun update(nowMs: Long, ready: Boolean, detected: Boolean, closed: Boolean, release: Double): Boolean {
        complete = rolling && (nowMs < started || nowMs - started >= duration * 1000.0)
        available = detected || (feeding && nowMs - lastSeen in 0..300L)
        blockerReady = feeding || closed
        feeding = gate.update(
            ready && !complete && release > 0.0 && release <= 1.0 && available && blockerReady, nowMs
        )
        if (feeding) {
            if (detected) lastSeen = nowMs
            if (!rolling) duration = release
        } else rolling = false
        return feeding
    }

    fun rollerCommitted(power: Double, nowMs: Long) {
        if (feeding && !rolling && power > 0.0 && power.isFinite()) {
            started = nowMs
            rolling = true
        }
    }
}
