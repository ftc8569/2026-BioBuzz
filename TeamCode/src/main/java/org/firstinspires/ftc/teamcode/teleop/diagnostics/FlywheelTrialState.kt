package org.firstinspires.ftc.teamcode.teleop.diagnostics

/** The capture owns a frozen model and buffer from a qualifying press until shutdown. */
internal class FlywheelTrialState(
    heldAtStart: Boolean,
    private val settings: () -> FlywheelTrialSettings?
) {
    private var previousHold = heldAtStart
    private var writing = false
    var capture: FlywheelTrialCapture? = null
        private set
    var status = "Ready"
        private set

    fun update(now: Long, hold: Boolean, cancel: Boolean, closed: Boolean, rpm: Double): FlywheelTrialEnd? {
        val pressed = hold && !previousHold
        previousHold = hold
        if (pressed && !cancel && !writing && capture == null) {
            val config = settings()
            status = when {
                !closed -> "Wait for confirmed blocker to close"
                config == null || !rpm.isFinite() -> "Invalid trial settings or flywheel 1 feedback"
                rpm > config.targetRpm * 0.01 -> "Wait for flywheel 1 to coast, then press RB again"
                else -> {
                    capture = FlywheelTrialCapture(config, now)
                    "Capturing"
                }
            }
        }
        val active = capture ?: return null
        return when {
            cancel -> FlywheelTrialEnd.CANCELED
            !hold -> FlywheelTrialEnd.RELEASED
            !rpm.isFinite() -> FlywheelTrialEnd.FAILED
            active.full -> FlywheelTrialEnd.BUFFER_FULL
            active.elapsedSeconds(now) >= active.settings.durationSeconds -> FlywheelTrialEnd.COMPLETED
            else -> null
        }
    }

    /** Only transfer ownership once output shutdown has been attempted. */
    fun finish(reason: FlywheelTrialEnd): FlywheelTrialCapture? {
        val finished = capture ?: return null
        capture = null
        writing = true
        status = "$reason. Writing capture."
        return finished
    }

    fun exportFinished(message: String) {
        writing = false
        status = message
    }
}
