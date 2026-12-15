package org.firstinspires.ftc.teamcode.Subsytem

import org.firstinspires.ftc.teamcode.hardware.attemptCleanup

/** Normal commits fail fast. Forced shutdown attempts all outputs and rethrows the first failure. */
internal inline fun outputWrites(force: Boolean, count: Int, write: (Int) -> Unit) {
    if (!force) {
        repeat(count, write)
        return
    }
    var failure: Throwable? = null
    repeat(count) { index ->
        failure = attemptCleanup(failure) { write(index) }
    }
    failure?.let { throw it }
}
