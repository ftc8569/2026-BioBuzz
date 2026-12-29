package org.firstinspires.ftc.teamcode.vision

import kotlin.math.*

internal const val METERS_PER_INCH = 0.0254
internal const val PIVOT_HEIGHT = 43.95 * METERS_PER_INCH

/** Field axes point toward blue (+X), away from the audience (+Y), and up (+Z). */
data class Vec3(val x: Double, val y: Double, val z: Double) {
    operator fun plus(b: Vec3) = Vec3(x + b.x, y + b.y, z + b.z)
    operator fun minus(b: Vec3) = Vec3(x - b.x, y - b.y, z - b.z)
    operator fun times(s: Double) = Vec3(x * s, y * s, z * s)
    fun norm() = sqrt(x * x + y * y + z * z)
    internal fun isFinite() = x.isFinite() && y.isFinite() && z.isFinite()
}

/** Row-major rotation matrix. */
class Mat3(private val m: DoubleArray) {
    internal operator fun get(index: Int) = m[index]

    operator fun times(v: Vec3) = Vec3(
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[3] * v.x + m[4] * v.y + m[5] * v.z,
        m[6] * v.x + m[7] * v.y + m[8] * v.z
    )

    operator fun times(b: Mat3) = Mat3(DoubleArray(9) { index ->
        val row = index / 3 * 3
        val col = index % 3
        m[row] * b[col] + m[row + 1] * b[col + 3] + m[row + 2] * b[col + 6]
    })

    fun transpose() = rows(m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8])
    fun yaw() = atan2(m[3], m[0])
    fun log() = rotationLog(m) { x, y, z -> Vec3(x, y, z) }

    companion object {
        val IDENTITY = rows(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        fun rows(vararg x: Double) = Mat3(x.copyOf())
        fun rotX(a: Double): Mat3 {
            val c = cos(a)
            val s = sin(a)
            return Mat3(doubleArrayOf(1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c))
        }

        fun rotY(a: Double): Mat3 {
            val c = cos(a)
            val s = sin(a)
            return Mat3(doubleArrayOf(c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c))
        }

        fun rotZ(a: Double): Mat3 {
            val c = cos(a)
            val s = sin(a)
            return Mat3(doubleArrayOf(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0))
        }

        fun yawPitchRoll(yaw: Double, pitch: Double, roll: Double) = rotZ(yaw) * rotY(pitch) * rotX(roll)
    }
}

/** Let the solver write directly into a residual buffer without creating a Vec3 on every evaluation. */
internal inline fun <T> rotationLog(m: DoubleArray, result: (Double, Double, Double) -> T): T {
    val cosine = ((m[0] + m[4] + m[8] - 1.0) / 2.0).coerceIn(-1.0, 1.0)
    val x = (m[7] - m[5]) * .5
    val y = (m[2] - m[6]) * .5
    val z = (m[3] - m[1]) * .5
    val sine = sqrt(x * x + y * y + z * z)
    val angle = atan2(sine, cosine)
    if (cosine < -.9999) {
        // Near a half turn, the skew part cannot determine the axis. Use the largest diagonal.
        val i = when {
            m[0] >= m[4] && m[0] >= m[8] -> 0
            m[4] >= m[8] -> 4
            else -> 8
        }
        val a = sqrt(((m[i] + 1.0) / 2.0).coerceAtLeast(0.0))
        if (a < 1e-10) return result(PI, 0.0, 0.0)
        val d = 4 * a
        val axis = when (i) {
            0 -> Vec3(a, (m[1] + m[3]) / d, (m[2] + m[6]) / d)
            4 -> Vec3((m[1] + m[3]) / d, a, (m[5] + m[7]) / d)
            else -> Vec3((m[2] + m[6]) / d, (m[5] + m[7]) / d, a)
        }
        val scale = angle / axis.norm()
        return result(axis.x * scale, axis.y * scale, axis.z * scale)
    }
    val scale = if (sine < 1e-10) 1.0 else angle / sine
    return result(x * scale, y * scale, z * scale)
}

data class Transform3(val p: Vec3, val r: Mat3) {
    operator fun times(b: Transform3) = Transform3(p + r * b.p, r * b.r)
    fun inverse(): Transform3 {
        val rt = r.transpose()
        return Transform3(rt * (p * -1.0), rt)
    }

    internal fun tipped(angle: Double) = Transform3(p.tipped(cos(angle), sin(angle)), Mat3.rotX(angle) * r)
}

private fun Vec3.tipped(c: Double, s: Double): Vec3 {
    val dz = z - PIVOT_HEIGHT
    return Vec3(x, c * y - s * dz, PIVOT_HEIGHT + (s * y + c * dz))
}

data class RobotPose(val xMeters: Double, val yMeters: Double, val headingRadians: Double) {
    fun asTransform() = Transform3(Vec3(xMeters, yMeters, 0.0), Mat3.rotZ(headingRadians))
}

internal fun RobotPose.isFinite() = xMeters.isFinite() && yMeters.isFinite() && headingRadians.isFinite()

/** FIRST 2026-27 STEP sticker corners. Convert Y-up CAD axes into our center-origin field. */
object HiveFieldModel {
    private val cadToField = Mat3.rows(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0)
    private val stickerToTagAxes = Mat3.rows(-1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0)
    private val t = sqrt(3.0) / 2.0
    private val clusters = arrayOf(
        Transform3(Vec3(-.53954, .8737950292, -.3444707674),
            Mat3.rows(1.0, 0.0, 0.0, 0.0, .5, -t, 0.0, t, .5)),
        Transform3(Vec3(-.10774, 1.29338, .38227),
            Mat3.rows(-1.0, 0.0, 0.0, 0.0, -.5, -t, 0.0, -t, .5)),
        Transform3(Vec3(.5399623190, .8737950292, .3444707674),
            Mat3.rows(-1.0, 0.0, 0.0, 0.0, .5, -t, 0.0, -t, -.5)),
        Transform3(Vec3(.10816, 1.29338, -.38227),
            Mat3.rows(1.0, 0.0, 0.0, 0.0, -.5, -t, 0.0, t, -.5))
    )
    private val localXInches = doubleArrayOf(15.0, 11.25, 5.75, 2.0)
    private val centers = Array(4) { position(clusters[it], 8.5) }
    private val tags = Array(16) {
        val cluster = clusters[it / 4]
        Transform3(position(cluster, localXInches[it % 4]), cadToField * cluster.r * stickerToTagAxes)
    }

    private fun position(cluster: Transform3, inches: Double): Vec3 {
        val sticker = Vec3(inches * METERS_PER_INCH, 2.75 * METERS_PER_INCH, 0.0)
        return cadToField * (cluster.p + cluster.r * sticker)
    }

    fun isRed(id: Int) = id in 30..37
    fun isBlue(id: Int) = id in 38..45

    /** Audience and opposite cell centers, in that order. */
    internal fun cellCenters(red: Boolean, angle: Double): Pair<Vec3, Vec3> {
        val c = cos(angle)
        val s = sin(angle)
        return centers[if (red) 1 else 2].tipped(c, s) to centers[if (red) 0 else 3].tipped(c, s)
    }

    internal fun nominal(id: Int) = if (id in 30..45) tags[id - 30] else null
    fun tagPose(id: Int, hiveAngleRadians: Double) = nominal(id)?.tipped(hiveAngleRadians)
}

enum class HiveTipState {
    AUDIENCE_SIDE_DOWN, OPPOSITE_SIDE_DOWN, TRANSITION, UNKNOWN;

    companion object {
        fun classify(red: Boolean, angle: Double?): HiveTipState {
            if (angle == null || !angle.isFinite()) return UNKNOWN
            val (front, back) = HiveFieldModel.cellCenters(red, angle)
            return when {
                abs(front.z - back.z) < .03 -> TRANSITION
                front.z < back.z -> AUDIENCE_SIDE_DOWN
                else -> OPPOSITE_SIDE_DOWN
            }
        }
    }
}
