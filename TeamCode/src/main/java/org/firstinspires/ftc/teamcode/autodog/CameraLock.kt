package org.firstinspires.ftc.teamcode.autodog

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl
import java.util.concurrent.TimeUnit

/** What to hold the ball camera at. A value of zero or less keeps what the camera chose for itself. */
data class CameraLockSettings(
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
 * While the stream settles, and when the lock is off, the camera is put on automatic first: it
 * keeps a manual exposure from an earlier run until it loses power. The settings may change while
 * it runs (the diagnostics page does that): they are applied at the next [update]. A value of zero
 * then means what the camera had chosen before anything was held.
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
    /** What the camera accepts, as JSON, once it streams; null for a control it does not have. */
    var limits = "null"
        private set
    private var streamingSince = Double.NaN
    private var applied: CameraLockSettings? = null
    // What the camera had chosen for itself, read when the first lock is made.
    private var chosenUs: Long? = null
    private var chosenGain: Int? = null
    private var chosenK: Int? = null

    fun update(now: Double) {
        val s = settings()
        if (!streaming()) {
            streamingSince = Double.NaN
            applied = null
            locked = false
            status = "waiting for the camera"
            return
        }
        if (streamingSince.isNaN()) {
            streamingSince = now
            limits = readLimits()
            release()
        }
        val before = applied
        if (s == before) return
        if (!s.enabled) {
            if (locked) release()
            locked = false
            applied = s
            status = "off: the camera adjusts itself"
            return
        }
        if (before != null && !before.enabled) { // switched on again: let it settle from here
            streamingSince = now
            applied = null
        }
        val left = s.settleS - (now - streamingSince)
        if (!locked && left > 0) {
            status = "letting the camera settle, %.1f s".format(left)
            return
        }
        status = listOf(lockExposure(s), lockGain(s), lockWhiteBalance(s)).joinToString(", ")
        applied = s
        locked = true
    }

    /** Back to automatic, as far as the camera can. */
    private fun release() {
        quietly {
            val c = exposure()
            if (c != null && c.isExposureSupported) {
                listOf(ExposureControl.Mode.AperturePriority, ExposureControl.Mode.ContinuousAuto, ExposureControl.Mode.Auto)
                    .firstOrNull { c.isModeSupported(it) }?.let { c.setMode(it) }
            }
        }
        quietly { chosenGain?.let { gain()?.setGain(it) } }
        quietly { whiteBalance()?.setMode(WhiteBalanceControl.Mode.AUTO) }
        chosenUs = null
        chosenGain = null
        chosenK = null
    }

    private fun readLimits(): String {
        var e = "null"
        var g = "null"
        var w = "null"
        quietly {
            exposure()?.let {
                e = "[${it.getMinExposure(TimeUnit.MICROSECONDS) / 1000.0},${it.getMaxExposure(TimeUnit.MICROSECONDS) / 1000.0}]"
            }
        }
        quietly { gain()?.let { g = "[${it.minGain},${it.maxGain}]" } }
        quietly { whiteBalance()?.let { w = "[${it.minWhiteBalanceTemperature},${it.maxWhiteBalanceTemperature}]" } }
        return "{\"camExposureMs\":$e,\"camGain\":$g,\"camWhiteBalanceK\":$w}"
    }

    private inline fun quietly(action: () -> Unit) {
        try {
            action()
        } catch (e: RuntimeException) { // a camera that refuses a control is still a camera
        }
    }

    private fun lockExposure(s: CameraLockSettings): String = try {
        val c = exposure()
        if (c == null || !c.isExposureSupported || !c.isModeSupported(ExposureControl.Mode.Manual)) {
            "exposure not lockable"
        } else {
            // Read before the mode changes: in manual mode the camera reports what it was last set to.
            val chosen = chosenUs ?: c.getExposure(TimeUnit.MICROSECONDS).also { chosenUs = it }
            val least = c.getMinExposure(TimeUnit.MICROSECONDS)
            val most = c.getMaxExposure(TimeUnit.MICROSECONDS)
            val us = when {
                s.exposureMs <= 0 -> chosen
                least in 1 until most -> (s.exposureMs * 1000).toLong().coerceIn(least, most)
                else -> (s.exposureMs * 1000).toLong()
            }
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
            val g = (chosenGain ?: c.gain.also { chosenGain = it }).let { if (s.gain > 0) s.gain else it }.coerceIn(c.minGain, maxOf(c.minGain, c.maxGain))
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
            val chosen = chosenK ?: c.whiteBalanceTemperature.also { chosenK = it }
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
