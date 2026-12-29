package org.firstinspires.ftc.teamcode.autodog

import kotlin.math.cos
import kotlin.math.sin

/** A detection projected onto the ball plane. cov is the 2x2 covariance [xx, xy, yx, yy] in m^2. */
class Projection(
    val x: Double,
    val y: Double,
    val cov: DoubleArray,
    val u: Double,
    val v: Double,
    /** Ray length from the camera to the hit point (m). */
    val range: Double,
    val color: Char? = null,
)

/**
 * Projects pixels onto the plane z = planeHeight in the tracker field frame, for one
 * robot pose. Port of python/autodog/geometry.py (design doc 2.1 to 2.4).
 *
 * Frames: field (x/y on the floor, z up), robot (x forward, y left, z up) and camera
 * (OpenCV: x right, y down, z forward). Matrices are 3x3, row major.
 */
class Projector(
    private val intrinsics: CameraIntrinsics,
    mount: CameraMount,
    val planeHeight: Double,
    val maxRange: Double,
) {
    private val rRc: DoubleArray
    private val tRc = doubleArrayOf(mount.x, mount.y, mount.z)
    private val camera = Transform()
    private val plusHeading = Transform()
    private val minusHeading = Transform()
    private val center = Ray()
    private val plus = Ray()
    private val minus = Ray()
    var poseX = 0.0; private set
    var poseY = 0.0; private set
    var poseTheta = Double.NaN; private set

    init {
        // Camera axes in robot axes for a level, forward-facing camera:
        // camera x (right) -> robot -y, camera y (down) -> robot -z, camera z -> robot +x.
        val robotFromCv = doubleArrayOf(
            0.0, 0.0, 1.0,
            -1.0, 0.0, 0.0,
            0.0, -1.0, 0.0,
        )
        rRc = mul3(mul3(mul3(rotZ(mount.yawRad), rotY(mount.pitchRad)), rotX(mount.rollRad)), robotFromCv)
        setPose(0.0, 0.0, 0.0)
    }

    /** The mount is fixed. A new field heading rotates only the first two rows. */
    private inner class Transform {
        val rotation = DoubleArray(9)
        val origin = DoubleArray(3)

        fun place(x: Double, y: Double, theta: Double) {
            val c = cos(theta)
            val s = sin(theta)
            for (i in 0..2) {
                rotation[i] = c * rRc[i] - s * rRc[i + 3]
                rotation[i + 3] = s * rRc[i] + c * rRc[i + 3]
                rotation[i + 6] = rRc[i + 6]
            }
            origin[0] = c * tRc[0] - s * tRc[1] + x
            origin[1] = s * tRc[0] + c * tRc[1] + y
            origin[2] = tRc[2]
        }
    }

    fun setPose(x: Double, y: Double, theta: Double) {
        if (theta == poseTheta && x == poseX && y == poseY) return
        poseX = x
        poseY = y
        poseTheta = theta
        camera.place(x, y, theta)
        plusHeading.place(x, y, theta + HEADING_STEP)
        minusHeading.place(x, y, theta - HEADING_STEP)
    }

    /** Scratch for one normalized pixel and its current plane intersection. */
    private class Ray {
        var xn = 0.0
        var yn = 0.0
        var x = 0.0
        var y = 0.0
        var range = 0.0

        fun hit(transform: Transform, plane: Double, limit: Double): Boolean {
            val r = transform.rotation
            val o = transform.origin
            range = (plane - o[2]) / (r[6] * xn + r[7] * yn + r[8])
            if (!range.isFinite() || range <= 0.0 || range > limit) return false
            x = o[0] + range * (r[0] * xn + r[1] * yn + r[2])
            y = o[1] + range * (r[3] * xn + r[4] * yn + r[5])
            return true
        }
    }

    /**
     * Undistorted, normalized image coordinates of a pixel. Same fixed-point
     * iteration (5 steps) as cv2.undistortPoints, which the Python tracker uses.
     */
    fun normalized(u: Double, v: Double): DoubleArray {
        val ray = Ray()
        ray.normalize(u, v)
        return doubleArrayOf(ray.xn, ray.yn)
    }

    private fun Ray.normalize(u: Double, v: Double) {
        val k1 = intrinsics.dist[0]
        val k2 = intrinsics.dist[1]
        val p1 = intrinsics.dist[2]
        val p2 = intrinsics.dist[3]
        val k3 = intrinsics.dist[4]
        val x0 = (u - intrinsics.cx) / intrinsics.fx
        val y0 = (v - intrinsics.cy) / intrinsics.fy
        var x = x0
        var y = y0
        for (i in 0 until 5) {
            val r2 = x * x + y * y
            val radial = 1.0 + ((k3 * r2 + k2) * r2 + k1) * r2
            if (radial <= 0.0) break
            val dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
            val dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
            x = (x0 - dx) / radial
            y = (y0 - dy) / radial
        }
        xn = x
        yn = y
    }

    private fun Ray.project(u: Double, v: Double, plane: Double, limit: Double): Boolean {
        normalize(u, v)
        return hit(camera, plane, limit)
    }

    /**
     * Projects one detection and propagates pixel noise through the projection
     * (central differences of +/- step pixels). Pose noise adds sigmaXy^2 I plus
     * sigmaTheta^2 j j^T with j = d(point)/d(theta). Null when the ray misses the
     * plane or is longer than maxRange.
     */
    fun project(
        u: Double,
        v: Double,
        pixelSigma: Double,
        step: Double = 0.5,
        poseSigmaXy: Double = 0.0,
        poseSigmaTheta: Double = 0.0,
    ): Projection? = projectAt(u, v, pixelSigma, step, poseSigmaXy, poseSigmaTheta, planeHeight, maxRange, null)

    /** Each color has its own center height. The camera transforms are shared across the frame. */
    internal fun project(det: PixelDetection, radius: Double, cfg: TrackerConfig): Projection? {
        val sigma = maxOf(cfg.pixelSigma, cfg.pixelSigmaPerRadius * det.radius)
        return projectAt(det.u, det.v, sigma, cfg.jacobianStepPx, cfg.poseSigmaXy, cfg.poseSigmaTheta,
            radius, cfg.maxRange, det.color)
    }

    private fun projectAt(
        u: Double, v: Double, sigma: Double, step: Double, poseSigmaXy: Double, poseSigmaTheta: Double,
        plane: Double, limit: Double, color: Char?,
    ): Projection? {
        if (!center.project(u, v, plane, limit)) return null
        if (!plus.project(u + step, v, plane, limit) || !minus.project(u - step, v, plane, limit)) return null
        val xu = (plus.x - minus.x) / (2 * step)
        val yu = (plus.y - minus.y) / (2 * step)
        if (!plus.project(u, v + step, plane, limit) || !minus.project(u, v - step, plane, limit)) return null
        val xv = (plus.x - minus.x) / (2 * step)
        val yv = (plus.y - minus.y) / (2 * step)

        val variance = sigma * sigma
        val translation = if (poseSigmaXy > 0) poseSigmaXy * poseSigmaXy else 0.0
        var xx = variance * (xu * xu + xv * xv) + translation
        var yy = variance * (yu * yu + yv * yv) + translation
        var xy = variance * (xu * yu + xv * yv)
        if (poseSigmaTheta > 0) {
            plus.xn = center.xn
            plus.yn = center.yn
            minus.xn = center.xn
            minus.yn = center.yn
            if (plus.hit(plusHeading, plane, limit) && minus.hit(minusHeading, plane, limit)) {
                val dx = (plus.x - minus.x) / (2 * HEADING_STEP)
                val dy = (plus.y - minus.y) / (2 * HEADING_STEP)
                val heading = poseSigmaTheta * poseSigmaTheta
                xx += heading * dx * dx
                xy += heading * dx * dy
                yy += heading * dy * dy
            }
        }
        return Projection(center.x, center.y, doubleArrayOf(xx, xy, xy, yy), u, v, center.range, color)
    }

    /** Field point -> pixel (the forward camera model), or null behind the camera. For tests and overlays. */
    fun fieldToPixel(x: Double, y: Double, z: Double): DoubleArray? {
        val rFc = camera.rotation
        val oF = camera.origin
        val px = x - oF[0]
        val py = y - oF[1]
        val pz = z - oF[2]
        // R_FC^T (p - o)
        val cx = rFc[0] * px + rFc[3] * py + rFc[6] * pz
        val cy = rFc[1] * px + rFc[4] * py + rFc[7] * pz
        val cz = rFc[2] * px + rFc[5] * py + rFc[8] * pz
        if (cz <= 1e-6) return null
        val xn = cx / cz
        val yn = cy / cz
        val d = intrinsics.dist
        val r2 = xn * xn + yn * yn
        val radial = 1.0 + ((d[4] * r2 + d[1]) * r2 + d[0]) * r2
        val xd = xn * radial + 2 * d[2] * xn * yn + d[3] * (r2 + 2 * xn * xn)
        val yd = yn * radial + d[2] * (r2 + 2 * yn * yn) + 2 * d[3] * xn * yn
        return doubleArrayOf(intrinsics.fx * xd + intrinsics.cx, intrinsics.fy * yd + intrinsics.cy)
    }

    private companion object {
        const val HEADING_STEP = 1e-3

        fun rotX(a: Double): DoubleArray {
            val c = cos(a)
            val s = sin(a)
            return doubleArrayOf(1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c)
        }

        fun rotY(a: Double): DoubleArray {
            val c = cos(a)
            val s = sin(a)
            return doubleArrayOf(c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c)
        }

        fun rotZ(a: Double): DoubleArray {
            val c = cos(a)
            val s = sin(a)
            return doubleArrayOf(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
        }

        fun mul3(a: DoubleArray, b: DoubleArray): DoubleArray {
            val out = DoubleArray(9)
            for (i in 0 until 3) for (j in 0 until 3) {
                out[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]
            }
            return out
        }
    }
}
