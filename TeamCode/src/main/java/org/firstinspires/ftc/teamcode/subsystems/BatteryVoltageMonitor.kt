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

    private val nominal = Sample(12.0, false)
    @Volatile var sample = nominal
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
        val worker = Thread.currentThread()
        var minimum = Double.POSITIVE_INFINITY
        for (i in sensors.indices) {
            if (worker.isInterrupted) return
            val reading = try {
                sensors[i].voltage
            } catch (_: RuntimeException) {
                // A failed hub must not prevent future polls or reading the other hub.
                continue
            }
            if (reading.isFinite() && reading > 0.0) minimum = minOf(minimum, reading)
        }
        // Publish complete polls only. Do not replace the previous sample during shutdown.
        if (worker.isInterrupted) return
        val previous = sample
        sample = when {
            !minimum.isFinite() -> nominal
            previous.valid && previous.volts == minimum -> previous
            else -> Sample(minimum, true)
        }
    }

    @Synchronized override fun close() {
        closed = true
        executor?.shutdownNow()
        executor = null
    }
}
