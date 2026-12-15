package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DcMotor

/** Resolve ownership during init; no controller metadata getters in the active loop. */
internal class BulkInputReader(
    hubs: List<LynxModule>, feedback: List<DcMotor>, diagnostics: List<DcMotor>
) {
    // SDK LynxController.getConnectionInfo delegates directly to its owning module.
    // Unlike USB serial alone, this distinguishes hubs on the same RS485 chain.
    private val feedbackConnections = feedback.map { it.controller.connectionInfo }.toSet()
    private val diagnosticConnections = diagnostics.map { it.controller.connectionInfo }.toSet()
    private val feedbackHubs = hubs.filter { it.connectionInfo in feedbackConnections }
    private val diagnosticHubs = hubs.filter { it.connectionInfo in diagnosticConnections }
    private val diagnosticOnlyHubs = diagnosticHubs.filter { it !in feedbackHubs }

    fun read(includeDiagnostics: Boolean, readFeedback: Boolean = true) {
        // SDK getBulkData clears and populates its cache. MANUAL motor getters then
        // decode this response without initiating another hub transaction.
        if (readFeedback) feedbackHubs.forEach { it.bulkData }
        if (includeDiagnostics) {
            val needed = if (readFeedback) diagnosticOnlyHubs else diagnosticHubs
            needed.forEach { it.bulkData }
        }
    }
}
