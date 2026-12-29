package org.firstinspires.ftc.teamcode.vision

/** Recover even if the camera repeats an old reply or an HTTP response never arrives. */
internal class SnapInputScheduler(private val clock: SnapScriptBridge) {
    internal enum class State { IDLE, PROBING, ACKNOWLEDGING }

    private var state = State.IDLE
    private var deadline = 0.0
    private var nextProbe = 0.0
    val waiting get() = state != State.IDLE

    inline fun update(output: DoubleArray, now: Double, normal: () -> DoubleArray, send: (DoubleArray) -> Boolean) {
        val reply = output.size >= 8 && output[0] == -1.0 && clock.accept(output, now)
        if (reply || state == State.PROBING && now >= deadline) state = State.ACKNOWLEDGING
        when (state) {
            State.ACKNOWLEDGING -> if (send(normal())) state = State.IDLE
            State.PROBING -> Unit
            State.IDLE -> if (now >= nextProbe) {
                nextProbe = now + 1000
                state = if (send(clock.syncProbe(now))) {
                    deadline = now + 350
                    State.PROBING
                } else {
                    // A failed response can still mean the camera applied the probe.
                    State.ACKNOWLEDGING
                }
            }
        }
    }
}
