package org.firstinspires.ftc.teamcode.hardware

/** Both transitions require a stable signal. Missing inputs immediately become unknown. */
internal class PollenBeam(private val debounceMs: Long) {
    var occupied: Boolean? = null
        private set
    private var candidate: Boolean? = null
    private var changedAtMs = 0L

    fun update(blocked: Boolean?, nowMs: Long) {
        if (candidate != blocked) {
            candidate = blocked
            changedAtMs = nowMs
        }
        if (blocked == null || nowMs - changedAtMs >= debounceMs) occupied = blocked
    }
}
