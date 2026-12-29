package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule

/** Capture each hub's mode before taking ownership and return it when the OpMode stops. */
internal class HubBulkCaching {
    private val originalModes = linkedMapOf<LynxModule, LynxModule.BulkCachingMode>()

    fun enableManual(hubs: List<LynxModule>) = setMode(hubs, LynxModule.BulkCachingMode.MANUAL)

    fun disable(hubs: List<LynxModule>) {
        setMode(hubs, LynxModule.BulkCachingMode.OFF)
        clear()
    }

    private fun setMode(hubs: List<LynxModule>, requested: LynxModule.BulkCachingMode) {
        val modes = hubs.associateWith { it.bulkCachingMode }
        for ((hub, mode) in modes) {
            originalModes.putIfAbsent(hub, mode)
            hub.bulkCachingMode = requested
        }
    }

    fun clear() = originalModes.keys.forEach { it.clearBulkCache() }

    fun restore() {
        var failure: Throwable? = null
        val entries = originalModes.entries.iterator()
        while (entries.hasNext()) {
            val (hub, mode) = entries.next()
            failure = attemptCleanup(failure) { hub.clearBulkCache() }
            failure = attemptCleanup(failure) {
                hub.bulkCachingMode = mode
                entries.remove()
            }
        }
        failure?.let { throw it }
    }
}
