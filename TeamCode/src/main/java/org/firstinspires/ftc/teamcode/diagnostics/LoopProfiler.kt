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

private const val PERCENTILE_CAPACITY = 1024
private const val NANOS_PER_MILLI = 1_000_000.0

/** Keep exact interval totals and a bounded tail of the newest measurements. */
private class StageWindow(private val stage: LoopStage) {
    private val tail = LongArray(PERCENTILE_CAPACITY)
    private var count = 0L
    private var total = 0L
    private var maximum = 0L

    fun record(elapsedNanos: Long) {
        val duration = elapsedNanos.coerceAtLeast(0L)
        tail[(count % tail.size).toInt()] = duration
        count++
        total += duration
        maximum = maxOf(maximum, duration)
    }

    fun clear() {
        count = 0
        total = 0
        maximum = 0
    }

    fun drain(include: Boolean): TimingSample? {
        if (count == 0L) return null
        val sample = if (include) {
            // Nothing in the expired interval survives the drain. Reuse its storage.
            val size = minOf(count, tail.size.toLong()).toInt()
            tail.sort(0, size)
            fun percentile(rank: Int) = tail[(size * rank + 99) / 100 - 1] / NANOS_PER_MILLI
            TimingSample(stage, count, total.toDouble() / count / NANOS_PER_MILLI, maximum / NANOS_PER_MILLI,
                percentile(95), percentile(99), size)
        } else null
        clear()
        return sample
    }
}

/** The voltage worker shares the timing windows. Hardware calls stay outside the lock. */
internal class LoopProfiler(@PublishedApi internal val nanoTime: () -> Long = System::nanoTime) {
    private val windows = Array(LoopStage.entries.size) { StageWindow(LoopStage.entries[it]) }
    private var lastReportNanos = nanoTime()
    private var previousLoopStart = 0L
    private var hasPrevious = false
    private var inLoop = false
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
        windows[stage.ordinal].record(elapsedNanos)
    }

    fun beginLoop() {
        val now = nanoTime()
        if (hasPrevious) {
            val interval = (now - previousLoopStart).coerceAtLeast(0L)
            latestIntervalMs = interval / NANOS_PER_MILLI
            record(LoopStage.LOOP_INTERVAL, interval)
        }
        previousLoopStart = now
        hasPrevious = true
        inLoop = true
    }

    fun endLoop() {
        if (inLoop) record(LoopStage.LOOP_WORK, nanoTime() - previousLoopStart)
        inLoop = false
    }

    @Synchronized fun reset() {
        windows.forEach { it.clear() }
        hasPrevious = false
        inLoop = false
        latestIntervalMs = 0.0
        lastReportNanos = nanoTime()
    }

    /** Drain every stage once per second, even when displaying only the loop interval. */
    @Synchronized fun snapshotIfDue(includeStages: Boolean = true): List<TimingSample>? {
        val now = nanoTime()
        if (now - lastReportNanos < 1_000_000_000L) return null
        lastReportNanos = now
        return windows.mapIndexedNotNull { index, window ->
            window.drain(includeStages || index == LoopStage.LOOP_INTERVAL.ordinal)
        }
    }
}
