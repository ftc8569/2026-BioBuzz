package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.robotcore.external.Telemetry

internal object PollenSlotTelemetry {
    private const val LABEL = "Pollen slots (1=flywheel -> 4=intake)"
    private const val LEGEND = "[X] occupied | [ ] empty | [?] unknown"

    fun format(slots: List<Boolean?>): String {
        require(slots.size == 4)
        return slots.map { occupied ->
            when (occupied) {
                true -> "[X]"
                false -> "[ ]"
                null -> "[?]"
            }
        }.joinToString(" ")
    }

    fun addRows(telemetry: Telemetry, slots: List<Boolean?>) {
        telemetry.addData(LABEL, format(slots))
        telemetry.addData("Beam legend", LEGEND)
    }
}
