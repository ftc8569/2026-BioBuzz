package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DcMotor

/** A synthetic SDK packet contains zeroes, which would look like blocked active-low beams. */
internal fun LynxModule.checkedBulkData(): LynxModule.BulkData {
    val packet = bulkData
    if (packet.isFake) throw AsyncSdkReads.ReadFailure("Bulk read failed on hub $moduleAddress")
    return packet
}

/**
 * Ride out short hub dropouts. The caller must hold its last good feedback on a tolerated frame.
 * Require both limits: one slow failed transaction can outlast the time limit by itself.
 */
internal class BulkReadGrace {
    private var failures = 0
    private var since = 0L
    val holding get() = failures > 0

    fun succeeded() { failures = 0 }

    fun tolerate(nowNanos: Long): Boolean {
        if (failures++ == 0) since = nowNanos
        return failures < MIN_FAILURES || nowNanos - since < MAX_NANOS
    }

    companion object {
        const val MIN_FAILURES = 3
        const val MAX_NANOS = 500_000_000L
    }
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
