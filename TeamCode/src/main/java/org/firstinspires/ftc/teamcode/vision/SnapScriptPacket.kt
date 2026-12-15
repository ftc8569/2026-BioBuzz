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

data class TimedVisionPose(val pose: RobotPose, val captureMillis: Double, val frameId: Double)

/** Display-only field-from-odometry rigid transform; preserves the independent raw stream. */
class VisionOdometryFusion {
    private companion object {
        const val HISTORY_CAPACITY = 1024
        const val HISTORY_MILLIS = 2000.0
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
    private var lastFrame = Double.NaN
    private var lastCapture = Double.NEGATIVE_INFINITY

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
        lastFrame = Double.NaN
        lastCapture = Double.NEGATIVE_INFINITY
    }

    fun update(now: Double, odometry: RobotPose, vision: TimedVisionPose?, gain: Double): RobotPose {
        if (now.isFinite()) record(now, odometry)
        if (vision != null && vision.frameId != lastFrame && vision.captureMillis >= lastCapture &&
            vision.captureMillis.isFinite() && gain.isFinite() && vision.pose.xMeters.isFinite() &&
            vision.pose.yMeters.isFinite() && vision.pose.headingRadians.isFinite()) {
            val historical = at(vision.captureMillis)
            if (historical != null) {
                val w = gain.coerceIn(0.0,1.0)
                // Blend the capture pose, then rebuild the rigid transform about that point.
                // Rotating heading alone leaves future translation in the wrong field axes.
                val predicted = fieldPose(historical)
                val captureX = predicted.xMeters + w*(vision.pose.xMeters-predicted.xMeters)
                val captureY = predicted.yMeters + w*(vision.pose.yMeters-predicted.yMeters)
                dh = wrapAngle(dh+w*wrapAngle(vision.pose.headingRadians-predicted.headingRadians))
                fieldCos = cos(dh)
                fieldSin = sin(dh)
                dx = captureX - (fieldCos * historical.xMeters - fieldSin * historical.yMeters)
                dy = captureY - (fieldSin * historical.xMeters + fieldCos * historical.yMeters)
                lastFrame=vision.frameId; lastCapture=vision.captureMillis
            }
        }
        return fieldPose(odometry)
    }

    private fun fieldPose(odometry: RobotPose) = RobotPose(
        fieldCos * odometry.xMeters - fieldSin * odometry.yMeters + dx,
        fieldSin * odometry.xMeters + fieldCos * odometry.yMeters + dy,
        wrapAngle(odometry.headingRadians+dh))

    /** Propagate one field-aligned vision pose using relative odometry, without moving odometry's origin. */
    fun projectVisionToNow(currentOdometry: RobotPose, vision: TimedVisionPose): RobotPose? {
        val capture=at(vision.captureMillis) ?: return null
        val alignment = vision.pose.headingRadians - capture.headingRadians
        val c = cos(alignment)
        val s = sin(alignment)
        val dx=currentOdometry.xMeters-capture.xMeters
        val dy=currentOdometry.yMeters-capture.yMeters
        return RobotPose(vision.pose.xMeters + c * dx - s * dy,
            vision.pose.yMeters + s * dx + c * dy,
            wrapAngle(vision.pose.headingRadians+currentOdometry.headingRadians-capture.headingRadians))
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
