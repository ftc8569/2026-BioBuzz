package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.wrapAngle
import kotlin.math.*

internal data class TimedVisionPose(
    val pose: RobotPose,
    val captureMillis: Double,
    val frameId: Double,
    val uncertaintyMillis: Double = 0.0,
    val receivedMillis: Double? = null
) {
    fun timingError(now: Double): String? = when {
        !(now - captureMillis).isFinite() || !(receivedMillis ?: now).isFinite() || !frameId.isFinite() ||
            !uncertaintyMillis.isFinite() || uncertaintyMillis !in 0.0..HiveVisionTuning.maxClockUncertaintyMs -> "Invalid capture or clock estimate"
        now - captureMillis > 250.0 -> "Stale capture"
        captureMillis - (receivedMillis ?: now) > uncertaintyMillis -> "Capture is in the future"
        else -> null
    }
}

/** Bounded odometry history, ordered by acquisition time even through ring wrap. */
private class PoseHistory {
    private companion object {
        const val CAPACITY = 1024
        const val DURATION_MS = 2000.0
    }

    private val times = DoubleArray(CAPACITY)
    private val poses = arrayOfNulls<RobotPose>(CAPACITY)
    private var oldest = 0
    private var size = 0
    private var cachedTime = Double.NaN
    private var cachedPose: RobotPose? = null
    val latestTime get() = if (size > 0) times[index(size - 1)] else Double.NaN

    private fun index(offset: Int) = (oldest + offset) % CAPACITY

    fun clear() {
        poses.fill(null)
        oldest = 0
        size = 0
        cachedTime = Double.NaN
        cachedPose = null
    }

    fun record(time: Double, pose: RobotPose) {
        // A fast loop may reuse a sample. Distinct poses can still share a timestamp.
        if (time == latestTime && pose == poses[index(size - 1)]) return
        while (size == CAPACITY || (size > 0 && times[oldest] < time - DURATION_MS)) {
            poses[oldest] = null
            oldest = index(1)
            size--
            // Also invalidate when we lose the first of several samples at the same time.
            if (size == 0 || times[oldest] >= cachedTime) {
                cachedTime = Double.NaN
                cachedPose = null
            }
        }
        val slot = index(size)
        times[slot] = time
        poses[slot] = pose
        size++
    }

    fun at(time: Double): RobotPose? {
        if (!time.isFinite() || size == 0 || time < times[oldest] || time > latestTime) return null
        if (time == cachedTime) return cachedPose

        var low = 0
        var high = size - 1
        while (low < high) {
            val middle = (low + high) / 2
            if (times[index(middle)] < time) low = middle + 1 else high = middle
        }
        val after = index(low)
        val before = index(maxOf(0, low - 1))
        val a = poses[before]!!
        val b = poses[after]!!
        val t = if (low == 0) 0.0 else (time - times[before]) / (times[after] - times[before])
        cachedPose = RobotPose(
            a.xMeters + t * (b.xMeters - a.xMeters),
            a.yMeters + t * (b.yMeters - a.yMeters),
            wrapAngle(a.headingRadians + t * wrapAngle(b.headingRadians - a.headingRadians))
        )
        cachedTime = time
        return cachedPose
    }
}

/** Correct the field alignment once per observation, then project that capture for each aim request. */
internal class VisionOdometryFusion(
    private val maxPositionErrorMeters: Double = HiveVisionTuning.maxPositionErrorMeters,
    private val maxHeadingErrorDegrees: Double = HiveVisionTuning.maxHeadingErrorDegrees,
    private val autoAlign: Boolean = false
) {
    private val history = PoseHistory()
    private val maxHeadingError = Math.toRadians(maxHeadingErrorDegrees)
    private var offsetX = 0.0
    private var offsetY = 0.0
    private var offsetHeading = 0.0
    private var c = 1.0
    private var s = 0.0
    private var previous: TimedVisionPose? = null
    private var accepted = false
    private var candidate: TimedVisionPose? = null
    var alignedToCamera = false
        private set
    private var field = RobotPose(0.0, 0.0, 0.0)
    var poseForAim: RobotPose? = null
        private set
    var rejection: String? = null
        private set

    internal fun odometryAt(captureMillis: Double) = history.at(captureMillis)

    fun reset() {
        history.clear()
        offsetX = 0.0
        offsetY = 0.0
        offsetHeading = 0.0
        c = 1.0
        s = 0.0
        previous = null
        candidate = null
        alignedToCamera = false
        accepted = false
        poseForAim = null
        rejection = null
    }

    fun update(
        sampleMillis: Double, odometry: RobotPose?, vision: TimedVisionPose?, gain: Double,
        projectForAim: Boolean = false, nowMillis: Double = sampleMillis, correctHeading: Boolean = true
    ): RobotPose {
        poseForAim = null
        rejection = null
        if (odometry == null || !odometry.isFinite() || !sampleMillis.isFinite()) {
            // Retain the displayed field pose, but don't interpolate across a sensor outage.
            // A preset supplies a fallback field frame. Without one, clearing
            // the acquired transform would send the robot back to local zero.
            if (history.latestTime.isFinite() && !autoAlign) reset()
            else if (history.latestTime.isFinite()) {
                history.clear()
                previous = null
                candidate = null
                accepted = false
            }
            rejection = "Odometry unavailable"
            return field
        }
        if (sampleMillis < history.latestTime) reset()
        history.record(sampleMillis, odometry)
        if (vision != null) rejection = observe(odometry, vision, gain, projectForAim, nowMillis, correctHeading)
        field = aligned(odometry)
        return field
    }

    private fun observe(
        odometry: RobotPose, vision: TimedVisionPose, gain: Double, projectForAim: Boolean, now: Double, correctHeading: Boolean
    ): String? {
        val last = previous
        val repeated = vision == last
        vision.timingError(now)?.let { return it }
        if (!vision.pose.isFinite() || !gain.isFinite()) return "Invalid capture or clock estimate"
        if (last != null && (vision.captureMillis < last.captureMillis || vision.frameId == last.frameId && !repeated)) {
            return "Out-of-order capture"
        }
        if (!repeated || projectForAim) {
            val capture = history.at(vision.captureMillis) ?: return "Waiting for odometry at capture"
            if (!repeated) correct(capture, vision, gain, correctHeading)
            if (projectForAim && accepted) poseForAim = project(odometry, vision.pose, capture)
        }
        return when {
            accepted -> null
            candidate != null -> "Waiting for a second consistent field fix"
            else -> "Camera pose disagrees with odometry"
        }
    }

    private fun correct(capture: RobotPose, vision: TimedVisionPose, gain: Double, correctHeading: Boolean) {
        previous = vision
        val predicted = aligned(capture)
        val dx = vision.pose.xMeters - predicted.xMeters
        val dy = vision.pose.yMeters - predicted.yMeters
        val dh = wrapAngle(vision.pose.headingRadians - predicted.headingRadians)
        accepted = hypot(dx, dy) <= maxPositionErrorMeters && abs(dh) <= maxHeadingError
        var initialize = false
        if (autoAlign && !alignedToCamera && gain > 0.0 && !accepted) {
            // Pedro starts at zero anywhere on the field. Confirm a distant initial
            // fix against a different image, accounting for motion between exposures.
            val prior = candidate
            val before = prior?.let { history.at(it.captureMillis) }
            if (prior != null && before != null && vision.captureMillis - prior.captureMillis in 1.0..750.0) {
                val expected = project(capture, prior.pose, before)
                val residual = hypot(vision.pose.xMeters - expected.xMeters, vision.pose.yMeters - expected.yMeters)
                initialize = residual <= min(maxPositionErrorMeters, .08) &&
                    abs(wrapAngle(vision.pose.headingRadians - expected.headingRadians)) <= min(maxHeadingError, Math.toRadians(4.0))
            }
            if (!initialize) {
                candidate = vision
                return
            }
            accepted = true
        }
        if (!accepted) return
        candidate = null
        if (gain > 0.0) alignedToCamera = true

        // Rotate around the capture position, preserving the blended position there.
        val weight = if (initialize) 1.0 else gain.coerceIn(0.0, 1.0)
        // With an off-center turret, servo error must not steer chassis yaw.
        if (correctHeading) offsetHeading = wrapAngle(offsetHeading + weight * dh)
        c = cos(offsetHeading)
        s = sin(offsetHeading)
        offsetX = predicted.xMeters + weight * dx - (c * capture.xMeters - s * capture.yMeters)
        offsetY = predicted.yMeters + weight * dy - (s * capture.xMeters + c * capture.yMeters)
    }

    private fun aligned(pose: RobotPose) = RobotPose(
        c * pose.xMeters - s * pose.yMeters + offsetX,
        s * pose.xMeters + c * pose.yMeters + offsetY,
        wrapAngle(pose.headingRadians + offsetHeading)
    )

    private fun project(current: RobotPose, vision: RobotPose, capture: RobotPose): RobotPose {
        val alignment = vision.headingRadians - capture.headingRadians
        val cosAngle = cos(alignment)
        val sinAngle = sin(alignment)
        val dx = current.xMeters - capture.xMeters
        val dy = current.yMeters - capture.yMeters
        return RobotPose(
            vision.xMeters + cosAngle * dx - sinAngle * dy,
            vision.yMeters + sinAngle * dx + cosAngle * dy,
            wrapAngle(vision.headingRadians + current.headingRadians - capture.headingRadians)
        )
    }
}
