package org.firstinspires.ftc.teamcode.hardware

/** Keep the first failure while making every independent shutdown attempt. */
internal inline fun attemptCleanup(previous: Throwable?, action: () -> Unit): Throwable? {
    try {
        action()
    } catch (failure: Throwable) {
        // Device driver linkage failures still warrant the remaining shutdown attempts.
        if (failure !is Exception && failure !is LinkageError) throw failure
        if (previous == null) return failure
        if (previous !== failure) previous.addSuppressed(failure)
    }
    return previous
}
