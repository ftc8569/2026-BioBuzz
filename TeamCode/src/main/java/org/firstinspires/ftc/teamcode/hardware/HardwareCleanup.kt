package org.firstinspires.ftc.teamcode.hardware

/** Keep the first failure while making every independent shutdown attempt. */
internal inline fun attemptCleanup(previous: Throwable?, action: () -> Unit): Throwable? {
    val failure = try {
        action()
        return previous
    } catch (error: Exception) {
        error
    } catch (error: LinkageError) {
        error
    }
    if (previous == null) return failure
    if (previous !== failure) previous.addSuppressed(failure)
    return previous
}
