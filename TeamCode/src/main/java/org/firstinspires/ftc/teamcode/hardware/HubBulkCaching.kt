package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.lynx.LynxModule.BulkCachingMode

/** Remember the first mode across repeated changes. Release ownership only after restoring it. */
internal class HubBulkCaching {
    private class Ownership(val hub: LynxModule, val original: BulkCachingMode)
    private val owned = ArrayList<Ownership>()

    fun enableManual(hubs: List<LynxModule>) = setMode(hubs, BulkCachingMode.MANUAL)

    fun disable(hubs: List<LynxModule>) {
        setMode(hubs, BulkCachingMode.OFF)
        clear()
    }

    private fun setMode(hubs: List<LynxModule>, requested: BulkCachingMode) {
        // Finish all metadata reads before changing any module.
        val modes = hubs.associateWith { it.bulkCachingMode }
        for ((hub, mode) in modes) {
            if (owned.none { it.hub == hub }) owned.add(Ownership(hub, mode))
            hub.bulkCachingMode = requested
        }
    }

    fun clear() {
        for (i in owned.indices) owned[i].hub.clearBulkCache()
    }

    fun restore() {
        var failure: Throwable? = null
        val entries = owned.iterator()
        while (entries.hasNext()) {
            val entry = entries.next()
            failure = attemptCleanup(failure) { entry.hub.clearBulkCache() }
            failure = attemptCleanup(failure) {
                entry.hub.bulkCachingMode = entry.original
                entries.remove()
            }
        }
        failure?.let { throw it }
    }
}
