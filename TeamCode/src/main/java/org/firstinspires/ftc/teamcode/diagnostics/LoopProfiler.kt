package org.firstinspires.ftc.teamcode.diagnostics

internal enum class LoopStage(val label: String) {
    LOOP_INTERVAL("Loop interval"),
    LOOP_WORK("Loop work total"),
    READ_INPUTS("Read inputs phase"),
    BULK_READ("Hub cache refresh and explicit bulk reads"),
    MATCH_INPUTS("Pollen beam and turret reads"),
    COMPUTE("Control compute phase"),
    WRITE_OUTPUTS("Write outputs phase"),
    DRIVE_TOTAL("Drive total"),
    DRIVE_ENCODERS("Drive encoder reads"),
    PINPOINT("Pinpoint location read"),
    VISION_ESTIMATES("Vision and odometry estimates"),
    LOCATION_RESET("Pinpoint initial pose write"),
    DRIVE_HOLD("Pedro hold update"),
    DRIVE_OUTPUT("Drive motor output commit"),
    DRIVE_TELEMETRY("Drive telemetry build"),
    MECHANISMS_TOTAL("Mechanisms total"),
    SHOOTER_CONTROL("Shooter control total"),
    SHOOTER_ENCODERS("Shooter encoder and velocity reads"),
    SHOOTER_LQR("Shooter LQR calculation"),
    SHOOTER_OUTPUT("Shooter motor output commit"),
    BLOCKER_OUTPUT("Blocker servo output commit"),
    INTAKE_OUTPUT("Intake motor writes"),
    TELEMETRY_BUILD("Main telemetry build and getters"),
    FIELD_PLOT("Field plot build and publish"),
    TELEMETRY_UPDATE("Telemetry update both outputs"),
    DS_TELEMETRY_UPDATE("Driver Station telemetry update"),
    PANELS_TELEMETRY_UPDATE("Panels telemetry update"),
    TIMING_REPORT("Timing report overhead"),
    VOLTAGE_POLL("Async voltage sensor poll (background)")
}

internal data class TimingSample(
    val stage: LoopStage,
    val calls: Long,
    val averageMs: Double,
    val maxMs: Double,
    val p95Ms: Double,
    val p99Ms: Double,
    val percentileCalls: Int
)

/** Locks protect timing data, and hardware calls and report formatting run outside them. */
internal class LoopProfiler(@PublishedApi internal val nanoTime: () -> Long = System::nanoTime) {
    private companion object {
        const val PERCENTILE_CAPACITY = 1024
        const val NANOS_PER_MILLI = 1_000_000.0
    }

    private val counts = LongArray(LoopStage.entries.size)
    private val totals = LongArray(counts.size)
    private val maxima = LongArray(counts.size)
    private val recent = Array(counts.size) { LongArray(PERCENTILE_CAPACITY) }
    private var lastReportNanos = nanoTime()
    private var previousLoopStart: Long? = null
    private var loopStart: Long? = null
    var latestIntervalMs = 0.0
        private set

    inline fun <T> measure(stage: LoopStage, block: () -> T): T {
        val start = nanoTime()
        try {
            return block()
        } finally {
            record(stage, nanoTime() - start)
        }
    }

    @PublishedApi
    @Synchronized internal fun record(stage: LoopStage, elapsedNanos: Long) {
        val i = stage.ordinal
        val duration = elapsedNanos.coerceAtLeast(0L)
        recent[i][(counts[i] % PERCENTILE_CAPACITY).toInt()] = duration
        counts[i]++
        totals[i] += duration
        maxima[i] = maxOf(maxima[i], duration)
    }

    fun beginLoop() {
        val now = nanoTime()
        previousLoopStart?.let {
            val interval = (now - it).coerceAtLeast(0L)
            latestIntervalMs = interval / NANOS_PER_MILLI
            record(LoopStage.LOOP_INTERVAL, interval)
        }
        previousLoopStart = now
        loopStart = now
    }

    fun endLoop() {
        loopStart?.let { record(LoopStage.LOOP_WORK, nanoTime() - it) }
        loopStart = null
    }

    @Synchronized fun reset() {
        counts.fill(0)
        totals.fill(0)
        maxima.fill(0)
        previousLoopStart = null
        latestIntervalMs = 0.0
        loopStart = null
        lastReportNanos = nanoTime()
    }

    /** Drain once per second. Uncalled stages are absent, not reported as zero-cost calls. */
    @Synchronized fun snapshotIfDue(includeStages: Boolean = true): List<TimingSample>? {
        val now = nanoTime()
        if (now - lastReportNanos < 1_000_000_000L) return null
        val samples = LoopStage.entries.mapNotNull { stage ->
            if (!includeStages && stage != LoopStage.LOOP_INTERVAL) return@mapNotNull null
            val i = stage.ordinal
            val calls = counts[i]
            if (calls == 0L) return@mapNotNull null
            val size = minOf(calls, PERCENTILE_CAPACITY.toLong()).toInt()
            val sorted = recent[i].copyOf(size)
            sorted.sort()
            fun percentile(percent: Int) = sorted[(size * percent + 99) / 100 - 1] / NANOS_PER_MILLI
            TimingSample(
                stage, calls, totals[i].toDouble() / calls / NANOS_PER_MILLI,
                maxima[i] / NANOS_PER_MILLI, percentile(95), percentile(99), size
            )
        }
        counts.fill(0)
        totals.fill(0)
        maxima.fill(0)
        lastReportNanos = now
        return samples
    }
}
