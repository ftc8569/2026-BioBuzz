package org.firstinspires.ftc.teamcode.Subsytem

/** Normal commits fail fast; forced shutdown attempts every device before rethrowing. */
internal inline fun outputWrites(force: Boolean, count: Int, write: (Int) -> Unit) {
    var failure: Throwable? = null
    for (index in 0 until count) {
        try { write(index) } catch (t: Throwable) {
            if (!force || (t !is Exception && t !is LinkageError)) throw t
            if (failure == null) failure = t else if (failure !== t) failure.addSuppressed(t)
        }
    }
    failure?.let { throw it }
}
