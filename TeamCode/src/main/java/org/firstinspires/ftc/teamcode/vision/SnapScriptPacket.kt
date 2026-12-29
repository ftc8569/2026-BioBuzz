package org.firstinspires.ftc.teamcode.vision

import kotlin.math.*

internal fun wrapAngle(a: Double) = atan2(sin(a), cos(a))

data class SnapScriptPacket(
    val camera: Vec3, val robot: RobotPose,
    val redAngle: Double?, val blueAngle: Double?,
    val cameraEntryMillis: Double, val gyroUsed: Boolean
) {
    companion object {
        /** SDK pads PythonOut to 32. Native LLResult.isValid is unrelated to this protocol. */
        fun decode(values: DoubleArray, forwardMeters: Double, leftMeters: Double,
                   opticalXAxisMountYaw: Double, nativeHeadingDirection: Double = -1.0,
                   nativeHeadingOffsetRadians: Double = 0.0): SnapScriptPacket? {
            if (values.size < 8 || !forwardMeters.isFinite() || !leftMeters.isFinite() ||
                !opticalXAxisMountYaw.isFinite() || !nativeHeadingOffsetRadians.isFinite()) return null
            for (i in 0 until 8) if (!values[i].isFinite()) return null
            if (nativeHeadingDirection != -1.0 && nativeHeadingDirection != 1.0) return null
            val flags = values[0].toInt()
            if (values[0] != flags.toDouble() || flags !in 1..15 || flags and 1 == 0 || flags and 6 == 0) return null
            if (values[7] <= 0.0) return null
            // Subtract the optical-axis mount zero before normalizing native turn direction.
            // A field-aligned gyro solve already uses CCW-positive robot orientation.
            val direction = if (flags and 8 != 0) 1.0 else nativeHeadingDirection
            val offset = if (flags and 8 != 0) 0.0 else nativeHeadingOffsetRadians
            val heading = wrapAngle((Math.toRadians(values[4]) - opticalXAxisMountYaw) * direction + offset)
            val c = cos(heading)
            val s = sin(heading)
            val x = values[1] - c * forwardMeters + s * leftMeters
            val y = values[2] - s * forwardMeters - c * leftMeters
            return SnapScriptPacket(Vec3(values[1],values[2],values[3]), RobotPose(x,y,heading),
                if (flags and 2 != 0) Math.toRadians(values[5]) else null,
                if (flags and 4 != 0) Math.toRadians(values[6]) else null,
                values[7], flags and 8 != 0)
        }
    }
}

internal data class TimedVisionPose(
    val pose: RobotPose, val captureMillis: Double, val frameId: Double, val uncertaintyMillis: Double = 0.0,
    val receivedMillis: Double? = null
)

internal fun RobotPose.isFinite() = xMeters.isFinite() && yMeters.isFinite() && headingRadians.isFinite()

/** Field-from-odometry alignment and motion compensation for a single accepted capture. */
internal class VisionOdometryFusion(
    private val maxPositionErrorMeters: Double = HiveVisionTuning.maxPositionErrorMeters,
    private val maxHeadingErrorDegrees: Double = HiveVisionTuning.maxHeadingErrorDegrees
) {
    private companion object {
        const val HISTORY_CAPACITY = 1024
        const val HISTORY_MILLIS = 2000.0
        const val MAX_CAPTURE_AGE_MILLIS = 250.0
    }

    private val sampleTimes = DoubleArray(HISTORY_CAPACITY)
    private val samplePoses = arrayOfNulls<RobotPose>(HISTORY_CAPACITY)
    private var oldest = 0
    private var sampleCount = 0
    private var cachedCaptureMillis = Double.NaN
    private var cachedCapturePose: RobotPose? = null
    private var dx = 0.0; private var dy = 0.0; private var dh = 0.0
    private var fieldCos = 1.0
    private var fieldSin = 0.0
    private var lastObservation: TimedVisionPose? = null
    private var lastObservationAccepted = false
    private var lastFieldPose = RobotPose(0.0, 0.0, 0.0)
    var poseForAim: RobotPose? = null
        private set
    var rejection: String? = null
        private set

    fun reset() {
        samplePoses.fill(null)
        oldest = 0
        sampleCount = 0
        cachedCaptureMillis = Double.NaN
        cachedCapturePose = null
        dx = 0.0
        dy = 0.0
        dh = 0.0
        fieldCos = 1.0
        fieldSin = 0.0
        lastObservation = null
        lastObservationAccepted = false
        poseForAim = null
        rejection = null
    }

    fun update(
        sampleMillis: Double, odometry: RobotPose?, vision: TimedVisionPose?, gain: Double,
        projectForAim: Boolean = false, nowMillis: Double = sampleMillis
    ): RobotPose {
        poseForAim = null
        rejection = null
        if (odometry == null || !odometry.isFinite() || !sampleMillis.isFinite()) {
            // An interpolation must not bridge a period of invalid odometry.
            if (sampleCount > 0) reset()
            rejection = "Odometry unavailable"
            return lastFieldPose
        }
        record(sampleMillis, odometry)
        if (vision != null) applyVision(odometry, vision, gain, projectForAim, nowMillis)
        lastFieldPose = fieldPose(odometry)
        return lastFieldPose
    }

    private fun applyVision(
        odometry: RobotPose, vision: TimedVisionPose, gain: Double, projectForAim: Boolean, nowMillis: Double
    ) {
        val age = nowMillis - vision.captureMillis
        val uncertainty = vision.uncertaintyMillis
        val received = vision.receivedMillis ?: nowMillis
        val previous = lastObservation
        rejection = when {
            !age.isFinite() || !received.isFinite() || !vision.pose.isFinite() || !vision.frameId.isFinite() ||
                !gain.isFinite() || !uncertainty.isFinite() ||
                uncertainty !in 0.0..HiveVisionTuning.maxClockUncertaintyMs -> "Invalid capture or clock estimate"
            age > MAX_CAPTURE_AGE_MILLIS -> "Stale capture"
            vision.captureMillis - received > uncertainty -> "Capture is in the future"
            previous != null && (vision.captureMillis < previous.captureMillis ||
                (vision.frameId == previous.frameId && vision != previous)) -> "Out-of-order capture"
            else -> null
        }
        if (rejection != null) return

        // Once classified, a frame cannot affect the transform again or become a different decision.
        if (vision != previous || projectForAim) {
            val historical = at(vision.captureMillis)
            if (historical == null) {
                rejection = "Waiting for odometry at capture"
                return
            }
            if (vision != previous) {
                lastObservation = vision
                val predicted = fieldPose(historical)
                val errorX = vision.pose.xMeters - predicted.xMeters
                val errorY = vision.pose.yMeters - predicted.yMeters
                val errorHeading = wrapAngle(vision.pose.headingRadians - predicted.headingRadians)
                lastObservationAccepted = hypot(errorX, errorY) <= maxPositionErrorMeters &&
                    abs(errorHeading) <= Math.toRadians(maxHeadingErrorDegrees)
                if (lastObservationAccepted) {
                    val weight = gain.coerceIn(0.0, 1.0)
                    // Anchor heading corrections at the capture position.
                    dh = wrapAngle(dh + weight * errorHeading)
                    fieldCos = cos(dh)
                    fieldSin = sin(dh)
                    dx = predicted.xMeters + weight * errorX -
                        (fieldCos * historical.xMeters - fieldSin * historical.yMeters)
                    dy = predicted.yMeters + weight * errorY -
                        (fieldSin * historical.xMeters + fieldCos * historical.yMeters)
                }
            }
            if (projectForAim && lastObservationAccepted) poseForAim = project(odometry, vision.pose, historical)
        }
        if (!lastObservationAccepted) rejection = "Camera pose disagrees with odometry"
    }

    private fun fieldPose(odometry: RobotPose) = RobotPose(
        fieldCos * odometry.xMeters - fieldSin * odometry.yMeters + dx,
        fieldSin * odometry.xMeters + fieldCos * odometry.yMeters + dy,
        wrapAngle(odometry.headingRadians + dh)
    )

    private fun project(current: RobotPose, vision: RobotPose, capture: RobotPose): RobotPose {
        val alignment = vision.headingRadians - capture.headingRadians
        val c = cos(alignment)
        val s = sin(alignment)
        val dx = current.xMeters - capture.xMeters
        val dy = current.yMeters - capture.yMeters
        return RobotPose(vision.xMeters + c * dx - s * dy,
            vision.yMeters + s * dx + c * dy,
            wrapAngle(vision.headingRadians + current.headingRadians - capture.headingRadians))
    }

    private fun index(offset: Int) = (oldest + offset) % HISTORY_CAPACITY

    private fun record(time: Double, pose: RobotPose) {
        if (sampleCount > 0 && time < sampleTimes[index(sampleCount - 1)]) reset()
        while (sampleCount == HISTORY_CAPACITY || (sampleCount > 0 && sampleTimes[oldest] < time - HISTORY_MILLIS)) {
            samplePoses[oldest] = null
            oldest = index(1)
            sampleCount--
            // Eviction can discard the capture's preceding sample or the first of equal timestamps.
            if (sampleCount == 0 || sampleTimes[oldest] >= cachedCaptureMillis) {
                cachedCaptureMillis = Double.NaN
                cachedCapturePose = null
            }
        }
        val slot = index(sampleCount)
        sampleTimes[slot] = time
        samplePoses[slot] = pose
        sampleCount++
    }

    private fun at(time: Double): RobotPose? {
        if (!time.isFinite() || sampleCount == 0 || time < sampleTimes[oldest] ||
            time > sampleTimes[index(sampleCount - 1)]) return null
        if (time == cachedCaptureMillis) return cachedCapturePose

        // Find the first sample at or after capture, even after the buffer wraps.
        var low = 0
        var high = sampleCount - 1
        while (low < high) {
            val middle = (low + high) / 2
            if (sampleTimes[index(middle)] < time) low = middle + 1 else high = middle
        }
        val before = index(maxOf(0, low - 1))
        val after = index(low)
        val previous = samplePoses[before]!!
        val next = samplePoses[after]!!
        val t = if (before == after) 0.0 else (time - sampleTimes[before]) / (sampleTimes[after] - sampleTimes[before])
        val pose = RobotPose(previous.xMeters + t * (next.xMeters - previous.xMeters),
            previous.yMeters + t * (next.yMeters - previous.yMeters),
            wrapAngle(previous.headingRadians + t * wrapAngle(next.headingRadians - previous.headingRadians)))
        cachedCaptureMillis = time
        cachedCapturePose = pose
        return pose
    }
}

enum class HiveTipState {
    AUDIENCE_SIDE_DOWN, OPPOSITE_SIDE_DOWN, TRANSITION, UNKNOWN;
    companion object {
        fun classify(red: Boolean, angle: Double?): HiveTipState {
            if (angle==null || !angle.isFinite()) return UNKNOWN
            val (audience, opposite) = HiveFieldModel.cellCenters(red, angle)
            val difference = audience.z - opposite.z
            return if(kotlin.math.abs(difference)<.03) TRANSITION else if(difference<0) AUDIENCE_SIDE_DOWN else OPPOSITE_SIDE_DOWN
        }
    }
}
