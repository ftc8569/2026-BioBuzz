package org.firstinspires.ftc.teamcode.commands

/** Spin-up can take seven seconds. Once feeding, require one uninterrupted transfer. */
internal class AutoShotTiming(private val transferDurationNanos: Long, private val started: Long) {
    enum class Result { RUNNING, COMPLETE, TIMED_OUT }

    private var feeding = false
    private var since = 0L

    fun update(now: Long, transferPower: Double): Result {
        val forward = transferPower.isFinite() && transferPower > 0.0
        if (!forward || (feeding && now - since < 0L)) feeding = false
        if (!feeding) {
            if (now - started >= 7_000_000_000L) return Result.TIMED_OUT
            if (!forward) return Result.RUNNING
            feeding = true
            since = now
        }
        return if (now - since >= transferDurationNanos) Result.COMPLETE else Result.RUNNING
    }
}
