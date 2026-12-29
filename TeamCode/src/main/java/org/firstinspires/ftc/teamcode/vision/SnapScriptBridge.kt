package org.firstinspires.ftc.teamcode.vision

import kotlin.math.abs

/** Pure SnapScript clock and input protocol. Mutated on the camera worker. */
class SnapScriptBridge {
    private var offset = Double.NaN
    private var halfRtt = Double.POSITIVE_INFINITY
    private var syncedAt = Double.NaN
    private var pending = Double.NaN
    private var sent = 0.0
    private var lastEntry = Double.NaN
    private var sequence = 0L

    companion object {
        private val originNanos = System.nanoTime()
        @JvmStatic fun monotonicMillis() = fromNanoTime(System.nanoTime())
        @JvmStatic fun fromNanoTime(nanos: Long) = (nanos - originNanos) / 1e6
    }

    private fun synchronizedAt(now: Double) =
        offset.isFinite() && now >= syncedAt && now - syncedAt <= 10_000.0

    fun awaitingSync() = pending.isFinite()

    fun syncProbe(nowRobotMs: Double): DoubleArray {
        pending = (++sequence).toDouble()
        sent = nowRobotMs.toFloat().toDouble() // Echoed timestamps use single precision on the wire.
        return DoubleArray(13).also {
            it[0] = 1.0
            it[1] = 1.0
            it[2] = pending
            it[3] = sent
        }
    }

    /** Field-aligned yaw, pitch and roll in degrees. All times use the same monotonic origin. */
    fun orientationInput(
        yawDeg: Double, pitchDeg: Double, rollDeg: Double,
        imuSampleRobotMs: Double, nowRobotMs: Double, captureLatencyMs: Double, useGyro: Boolean
    ): DoubleArray {
        val synced = synchronizedAt(nowRobotMs)
        return doubleArrayOf(
            1.0, 0.0, sequence.toDouble(), nowRobotMs, yawDeg, pitchDeg, rollDeg, imuSampleRobotMs,
            if (useGyro) 1.0 else 0.0, if (offset.isFinite()) offset else 0.0,
            if (synced) uncertaintyMs(nowRobotMs) else 0.0, if (synced) 1.0 else 0.0, captureLatencyMs
        )
    }

    fun accept(out: DoubleArray?, receiveRobotMs: Double): Boolean {
        if (out == null || out.size < 8 || !receiveRobotMs.isFinite() || !out.all(Double::isFinite)) return false
        val flags = out[0]
        if (flags == -1.0) return acceptEcho(out, receiveRobotMs)
        if (flags !in 0.0..15.0 || flags != flags.toInt().toDouble() || out[7] == lastEntry) return false
        recordEntry(out[7])
        return true
    }

    private fun acceptEcho(out: DoubleArray, now: Double): Boolean {
        if (out[7] != 1.0 || out[1] != pending || out[2] != sent) return false
        val t1 = out[3]
        val t2 = out[4]
        val rtt = (now - sent) - (t2 - t1)
        val margin = .5 * Math.ulp(t1.toFloat()) + .5 * Math.ulp(t2.toFloat()) + .5 * Math.ulp(sent.toFloat())
        if (t2 < t1 || now < sent || rtt < -2 * margin || rtt > 1000.0) return false
        pending = Double.NaN
        recordEntry(t1)
        val uncertainty = rtt.coerceAtLeast(0.0) / 2 + margin
        if (!synchronizedAt(now) || now - syncedAt > 5000.0 || uncertainty <= halfRtt) {
            offset = ((sent - t1) + (now - t2)) / 2
            halfRtt = uncertainty
            syncedAt = now
        }
        return true
    }

    private fun recordEntry(entry: Double) {
        if (lastEntry.isFinite() && entry < lastEntry) {
            offset = Double.NaN
            halfRtt = Double.POSITIVE_INFINITY
            syncedAt = Double.NaN
        }
        lastEntry = entry
    }

    /** Includes 50 ppm drift since the selected probe. */
    fun uncertaintyMs(nowRobotMs: Double) =
        if (synchronizedAt(nowRobotMs)) halfRtt + abs(nowRobotMs - syncedAt) * 50e-6 else Double.POSITIVE_INFINITY

    /** Capture estimate and uncertainty, or an empty array when no estimate is available. */
    fun captureTime(
        poseOut: DoubleArray?, captureLatencyMs: Double, nowRobotMs: Double, dispatchAllowanceMs: Double
    ): DoubleArray {
        if (poseOut == null || poseOut.size < 8 || poseOut[0] < 0.0 || !synchronizedAt(nowRobotMs) ||
            captureLatencyMs !in 0.0..250.0 || !dispatchAllowanceMs.isFinite() || dispatchAllowanceMs < 0.0 ||
            !poseOut.all(Double::isFinite)) return DoubleArray(0)
        return doubleArrayOf(
            poseOut[7] - captureLatencyMs + offset,
            uncertaintyMs(nowRobotMs) + dispatchAllowanceMs
        )
    }
}
