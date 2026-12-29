package org.firstinspires.ftc.teamcode.hardware

/** The raw reading is also the debounce candidate. A missing input invalidates both. */
internal class PollenBeam(private val debounceMs: Long) {
    var raw: Boolean? = null
        private set
    var occupied: Boolean? = null
        private set
    private var changedAtMs = 0L

    fun update(blocked: Boolean?, nowMs: Long) {
        if (raw != blocked) {
            raw = blocked
            changedAtMs = nowMs
        }
        if (blocked == null || nowMs - changedAtMs >= debounceMs) occupied = blocked
    }
}
