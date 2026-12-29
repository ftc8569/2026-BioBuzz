package org.firstinspires.ftc.teamcode.hardware

/** A complete snapshot authorizes one write, consumed even if a device fails. */
internal class HardwareFrame(private val read: () -> Unit, private val write: () -> Unit) {
    private var pending: (() -> Unit)? = null

    fun begin() {
        pending = null
        read()
        pending = write
    }

    fun commit() {
        val action = checkNotNull(pending) { "No complete hardware snapshot for this frame" }
        pending = null
        action()
    }
}
