package org.firstinspires.ftc.teamcode.teleop.diagnostics

import java.io.File
import java.util.UUID
import org.firstinspires.ftc.teamcode.subsystems.FlywheelLqrConfig

internal data class FlywheelTrialSettings(
    val targetRpm: Double,
    val durationSeconds: Double,
    val model: FlywheelLqrConfig,
    val trimGain: Double
)

internal enum class FlywheelTrialEnd { COMPLETED, RELEASED, CANCELED, BUFFER_FULL, OPMODE_STOP, FAILED }

/** One bounded step response. The producer hands the buffer to the writer after the motors stop. */
internal class FlywheelTrialCapture(
    val settings: FlywheelTrialSettings,
    private val startedNanos: Long,
    private val capacity: Int = 16_384,
    private val id: UUID = UUID.randomUUID()
) {
    private companion object {
        const val WIDTH = 8
        const val BATTERY_VALID = 4
    }

    // A row is contiguous for both the tick that appends it and the writer that drains it.
    private val frames = DoubleArray(Math.multiplyExact(WIDTH, capacity))
    private var size = 0
    val full: Boolean get() = size == capacity

    fun elapsedSeconds(nowNanos: Long): Double = (nowNanos - startedNanos) / 1e9

    fun append(
        nowNanos: Long,
        rpm: Double,
        duty: Double,
        batteryVolts: Double,
        batteryValid: Boolean,
        requestedVolts: Double,
        trimVolts: Double,
        controlDtSeconds: Double
    ) {
        check(!full)
        val offset = size * WIDTH
        frames[offset] = elapsedSeconds(nowNanos)
        frames[offset + 1] = rpm
        frames[offset + 2] = duty
        frames[offset + 3] = batteryVolts
        frames[offset + BATTERY_VALID] = if (batteryValid) 1.0 else 0.0
        frames[offset + 5] = requestedVolts
        frames[offset + 6] = trimVolts
        frames[offset + 7] = controlDtSeconds
        size++
    }

    fun export(directory: File, end: FlywheelTrialEnd, stoppedNanos: Long): File {
        check(directory.isDirectory || directory.mkdirs()) { "Cannot create ${directory.absolutePath}" }
        val destination = File(directory, "$id.json")
        val temporary = File(directory, "$id.tmp")
        val model = settings.model
        try {
            temporary.bufferedWriter().use { writer ->
                writer.write("""{"schema_version":1,"trial_id":"$id","source":"diagnostic","end":"${end.name}","stopped_seconds":${elapsedSeconds(stoppedNanos)},"settings":{""")
                writer.write(""""target_rpm":${settings.targetRpm},"duration_seconds":${settings.durationSeconds},"trim_gain":${settings.trimGain},"controller":{""")
                writer.write(""""kV":${model.kV},"kA":${model.kA},"rpm_tolerance":${model.rpmTolerance},"voltage_tolerance":${model.voltageTolerance},"static_volts":${model.staticVolts}}},""")
                writer.write(""""columns":["time_seconds","rpm","duty","battery_volts","battery_valid","requested_volts","trim_volts","control_dt_seconds"],"frames":[""")
                for (index in 0 until size) {
                    if (index > 0) writer.write(",")
                    writer.newLine()
                    writer.write("[")
                    for (column in 0 until WIDTH) {
                        if (column > 0) writer.write(",")
                        val value = frames[index * WIDTH + column]
                        writer.write(when {
                            column == BATTERY_VALID -> if (value == 1.0) "true" else "false"
                            value.isFinite() -> value.toString()
                            else -> "null"
                        })
                    }
                    writer.write("]")
                }
                writer.write("]}\n")
            }
            check(temporary.renameTo(destination)) { "Cannot publish ${destination.absolutePath}" }
        } finally {
            temporary.delete()
        }
        return destination
    }
}
