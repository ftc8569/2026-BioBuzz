package org.firstinspires.ftc.teamcode.autodog

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl
import java.util.concurrent.TimeUnit

/** What to hold the ball camera at. A value of zero or less keeps what the camera chose for itself. */
class CameraLockSettings(
    /** False leaves the camera on automatic. */
    val enabled: Boolean = true,
    /** Seconds of streaming before the camera's own choice is frozen. */
    val settleS: Double = 1.5,
    val exposureMs: Double = 0.0,
    val gain: Int = 0,
    val whiteBalanceK: Int = 0,
)

/**
 * Stops the ball camera from adjusting itself.
 *
 * A webcam picks its exposure and white balance from whatever is in view. With the camera of
 * this robot in one room on 2026-12-17, the same grey floor read 9% bluer or redder and from
 * 128 to 183 in brightness, depending only on where the camera pointed. The detector's color
 * thresholds then meet a different picture as the robot turns. So once the stream has run for
 * [CameraLockSettings.settleS], the exposure, gain and white balance that the camera chose
 * are read back and held (or the values in the settings, where they are given).
 *
 * Point the robot at the FIELD while it is in init: what it sees then decides the picture for
 * the whole run. A control that the camera does not have is left alone and named in [status].
 *
 * Call [update] every loop. The controls come from suppliers so that it is tested off the robot.
 */
class CameraLock(
    private val settings: () -> CameraLockSettings,
    private val streaming: () -> Boolean,
    private val exposure: () -> ExposureControl?,
    private val gain: () -> GainControl?,
    private val whiteBalance: () -> WhiteBalanceControl?,
) {
    var status = "waiting for the camera"
        private set
    var locked = false
        private set
    private var streamingSince = Double.NaN

    fun update(now: Double) {
        if (locked) return
        val s = settings()
        if (!s.enabled) {
            streamingSince = Double.NaN
            status = "off: the camera adjusts itself"
            return
        }
        if (!streaming()) {
            streamingSince = Double.NaN
            status = "waiting for the camera"
            return
        }
        if (!streamingSince.isFinite() || now < streamingSince) streamingSince = now
        val left = s.settleS - (now - streamingSince)
        if (left > 0) {
            status = "letting the camera settle, %.1f s".format(left)
            return
        }
        status = listOf(lockExposure(s), lockGain(s), lockWhiteBalance(s)).joinToString(", ")
        locked = true
    }

    private fun lockExposure(s: CameraLockSettings): String = try {
        val c = exposure()
        if (c == null || !c.isExposureSupported || !c.isModeSupported(ExposureControl.Mode.Manual)) {
            "exposure not lockable"
        } else {
            // Read before the mode changes: in manual mode the camera reports what it was last set to.
            val chosenUs = c.getExposure(TimeUnit.MICROSECONDS)
            val us = if (s.exposureMs > 0) (s.exposureMs * 1000).toLong() else chosenUs
            if (us <= 0 || us == ExposureControl.unknownExposure) {
                "exposure unknown, left on automatic"
            } else if (c.setMode(ExposureControl.Mode.Manual) && c.setExposure(us, TimeUnit.MICROSECONDS)) {
                "exposure %.1f ms".format(us / 1000.0)
            } else {
                "exposure refused"
            }
        }
    } catch (e: RuntimeException) {
        "exposure failed (${e.javaClass.simpleName})"
    }

    private fun lockGain(s: CameraLockSettings): String = try {
        val c = gain()
        if (c == null) {
            "gain not lockable"
        } else {
            val min = c.minGain
            val g = (if (s.gain > 0) s.gain else c.gain).coerceIn(min, maxOf(min, c.maxGain))
            if (c.setGain(g)) "gain $g" else "gain refused"
        }
    } catch (e: RuntimeException) {
        "gain failed (${e.javaClass.simpleName})"
    }

    private fun lockWhiteBalance(s: CameraLockSettings): String = try {
        val c = whiteBalance()
        if (c == null) {
            "white balance not lockable"
        } else {
            val chosen = c.whiteBalanceTemperature
            val k = if (s.whiteBalanceK > 0) s.whiteBalanceK else chosen
            if (k <= 0) {
                "white balance unknown, left on automatic"
            } else if (c.setMode(WhiteBalanceControl.Mode.MANUAL) && c.setWhiteBalanceTemperature(k)) {
                "white balance $k K"
            } else {
                "white balance refused"
            }
        }
    } catch (e: RuntimeException) {
        "white balance failed (${e.javaClass.simpleName})"
    }
}
