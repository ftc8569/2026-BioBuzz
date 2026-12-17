package org.firstinspires.ftc.teamcode.commands

/** Bound spin-up and readiness recovery while allowing the full uninterrupted transfer. */
internal class AutoShotTiming(private val transferDurationNanos: Long, private val started: Long) {
    enum class Result { RUNNING, COMPLETE, TIMED_OUT }

    private var transferStarted: Long? = null

    fun update(now: Long, transferPower: Double): Result {
        if (transferPower <= 0.0) transferStarted = null
        if (transferStarted == null && now - started >= 7_000_000_000L) return Result.TIMED_OUT
        if (transferPower <= 0.0) return Result.RUNNING
        val start = transferStarted ?: now.also { transferStarted = it }
        return if (now - start >= transferDurationNanos) Result.COMPLETE else Result.RUNNING
    }
}
