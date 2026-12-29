package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.hardware.PollenSensors

internal object PollenSlotTelemetry {
    private const val LABEL = "Pollen slots (1=flywheel -> 4=intake)"
    private const val LEGEND = "[X] occupied | [ ] empty | [?] unknown"

    fun format(slots: List<Boolean?>): String {
        require(slots.size == 4)
        return render { slots[it] }
    }

    private inline fun render(occupied: (Int) -> Boolean?): String = buildString(15) {
        repeat(4) { i ->
            if (i != 0) append(' ')
            append(when (occupied(i)) {
                true -> "[X]"
                false -> "[ ]"
                null -> "[?]"
            })
        }
    }

    fun addRows(telemetry: Telemetry, sensors: PollenSensors) {
        telemetry.addData(LABEL, render { sensors.occupied(it) })
        telemetry.addData("Beam legend", LEGEND)
    }
}
