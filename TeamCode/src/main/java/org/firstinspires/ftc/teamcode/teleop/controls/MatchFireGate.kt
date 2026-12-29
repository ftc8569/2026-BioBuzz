package org.firstinspires.ftc.teamcode.teleop.controls

/** Require stable alignment and speed before each feed. Any failed interlock closes it immediately. */
internal class MatchFireGate {
    private var readySince: Long? = null

    fun update(ready: Boolean, nowMs: Long): Boolean {
        if (!ready) {
            readySince = null
            return false
        }
        val since = readySince ?: nowMs.also { readySince = it }
        return nowMs - since >= 100
    }
}
