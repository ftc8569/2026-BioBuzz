package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DcMotor

/** A synthetic SDK packet contains zeroes, which would look like blocked active-low beams. */
internal fun LynxModule.checkedBulkData(): LynxModule.BulkData {
    val packet = bulkData
    if (packet.isFake) throw AsyncSdkReads.ReadFailure("Bulk read failed on hub $moduleAddress")
    return packet
}

/** Resolve module ownership once. The active loop only follows a precomputed array. */
internal class BulkInputReader(
    hubs: List<LynxModule>, feedback: List<DcMotor>, diagnostics: List<DcMotor>,
    readAll: Boolean = false
) {
    private val mechanismHubs = if (readAll) hubs.toTypedArray() else null
    private val feedbackOnly: Array<LynxModule>
    private val diagnosticsOnly: Array<LynxModule>
    private val both: Array<LynxModule>

    init {
        // Unlike a USB serial alone, connectionInfo includes the module address.
        val owners = hubs.associateWith { it.connectionInfo }
        fun resolve(motors: List<DcMotor>): Array<LynxModule> {
            val connections = motors.mapTo(mutableSetOf()) { it.controller.connectionInfo }
            return owners.filterValues { it in connections }.keys.toTypedArray()
        }
        feedbackOnly = resolve(feedback)
        diagnosticsOnly = resolve(diagnostics)
        both = feedbackOnly + diagnosticsOnly.filterNot { it in feedbackOnly }
    }

    fun read(includeDiagnostics: Boolean, readFeedback: Boolean = true) {
        val plan = mechanismHubs ?: when {
            readFeedback && includeDiagnostics -> both
            readFeedback -> feedbackOnly
            includeDiagnostics -> diagnosticsOnly
            else -> return
        }
        // getBulkData refreshes the cache used by subsequent MANUAL motor reads.
        for (hub in plan) hub.checkedBulkData()
    }
}
