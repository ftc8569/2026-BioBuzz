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
    capacity: Int = 16_384,
    private val id: UUID = UUID.randomUUID()
) {
    private val frames = Array(8) { DoubleArray(capacity) }
    private var size = 0
    val full: Boolean get() = size == frames[0].size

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
        frames[0][size] = elapsedSeconds(nowNanos)
        frames[1][size] = rpm
        frames[2][size] = duty
        frames[3][size] = batteryVolts
        frames[4][size] = if (batteryValid) 1.0 else 0.0
        frames[5][size] = requestedVolts
        frames[6][size] = trimVolts
        frames[7][size] = controlDtSeconds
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
                writer.write(""""kV":${model.kV},"kA":${model.kA},"rpm_tolerance":${model.rpmTolerance},"voltage_tolerance":${model.voltageTolerance}}},""")
                writer.write(""""columns":["time_seconds","rpm","duty","battery_volts","battery_valid","requested_volts","trim_volts","control_dt_seconds"],"frames":[""")
                for (index in 0 until size) {
                    if (index > 0) writer.write(",")
                    writer.newLine()
                    writer.write("[")
                    for (column in frames.indices) {
                        if (column > 0) writer.write(",")
                        val value = frames[column][index]
                        writer.write(when {
                            column == 4 -> if (value == 1.0) "true" else "false"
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
