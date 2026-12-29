package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit

/** Hardware reads stay on one worker; control loops only read the volatile snapshot. */
internal class BatteryVoltageMonitor(private val sensors: List<VoltageSensor>) : AutoCloseable {
    internal data class Sample(val volts: Double, val valid: Boolean)

    @Volatile var sample = Sample(12.0, false)
        private set
    val voltage: Double get() = sample.volts
    @Volatile internal var profiler: LoopProfiler? = null
    private var executor: ScheduledExecutorService? = null
    private var closed = false

    @Synchronized fun start() {
        if (closed || executor != null) return
        executor = Executors.newSingleThreadScheduledExecutor { task ->
            Thread(task, "BioBuzz battery voltage").apply { isDaemon = true }
        }.also {
            it.scheduleWithFixedDelay({ pollOnce() }, 0, 250, TimeUnit.MILLISECONDS)
        }
    }

    internal fun pollOnce() {
        val timing = profiler
        if (timing == null) readVoltage() else timing.measure(LoopStage.VOLTAGE_POLL) { readVoltage() }
    }

    private fun readVoltage() {
        var minimum = Double.POSITIVE_INFINITY
        for (sensor in sensors) {
            if (Thread.currentThread().isInterrupted) return
            val sample = try {
                sensor.voltage
            } catch (_: RuntimeException) {
                // A failed hub must not prevent future polls or reading the other hub.
                continue
            }
            if (sample.isFinite() && sample > 0.0) minimum = minOf(minimum, sample)
        }
        sample = if (minimum.isFinite()) Sample(minimum, true) else Sample(12.0, false)
    }

    @Synchronized override fun close() {
        closed = true
        executor?.shutdownNow()
        executor = null
    }
}
