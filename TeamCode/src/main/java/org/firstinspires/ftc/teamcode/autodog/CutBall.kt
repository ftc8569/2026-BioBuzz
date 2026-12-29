package org.firstinspires.ftc.teamcode.autodog

import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

/**
 * The circle of a ball that the image edge cuts off, from the part of its outline that is in view.
 * Port of `_uncut` and `_area_in_view` in python/autodog/detect.py.
 *
 * The enclosing circle of a cut ball is centered on what is left of it: with 60% of the ball
 * cut off, the center is half a radius out and the radius is halved. That happens to the ball
 * the robot is about to reach, at the bottom of the image. A circle through the outline points
 * away from the edge gives the whole ball back; its center may lie outside the image.
 */
object CutBall {
    /** A blob this close to the image edge may be cut off by it. */
    const val EDGE_PX = 2
    /** The fitted circle is at most this many times the enclosing circle. */
    const val MAX_GROWTH = 3.0
    /** Of the radius: how far the outline may be from the fitted circle. */
    const val MAX_RMS = 0.08

    /**
     * Returns (u, v, radius), or null when the outline ([xs], [ys]) does not touch the edge of
     * the [w] x [h] image or does not make a believable circle. [r] is the enclosing circle's radius.
     */
    fun fit(xs: DoubleArray, ys: DoubleArray, w: Int, h: Int, r: Double): DoubleArray? {
        if (xs.size < 8 || xs.size != ys.size || !(r > 0.0)) return null
        var touches = false
        val m = EDGE_PX + 1
        val keep = IntArray(xs.size)
        var n = 0
        for (i in xs.indices) {
            val x = xs[i]
            val y = ys[i]
            if (x <= EDGE_PX || y <= EDGE_PX || x + 1 >= w - EDGE_PX || y + 1 >= h - EDGE_PX) touches = true
            if (x > m && y > m && x < w - 1 - m && y < h - 1 - m) keep[n++] = i
        }
        if (!touches || n < 8) return null

        // Reject dents and shadows once. Only the second fit needs an RMS check.
        val first = solve(xs, ys, keep, n) ?: return null
        val errors = DoubleArray(n) { i -> residual(xs, ys, keep[i], first) }
        val sorted = errors.sortedArray()
        val median = (sorted[(n - 1) / 2] + sorted[n / 2]) * 0.5
        val limit = max(1.0, 2.0 * median)
        n = 0
        for (i in errors.indices) if (errors[i] <= limit) keep[n++] = keep[i]
        if (n < 8) return null
        val c = solve(xs, ys, keep, n) ?: return null
        if (c[2] < 0.9 * r || c[2] > MAX_GROWTH * r) return null
        var sum = 0.0
        for (i in 0 until n) {
            val error = residual(xs, ys, keep[i], c)
            sum += error * error
        }
        return c.takeIf { sqrt(sum / n) <= MAX_RMS * c[2] }
    }

    private fun residual(xs: DoubleArray, ys: DoubleArray, i: Int, circle: DoubleArray) =
        abs(hypot(xs[i] - circle[0], ys[i] - circle[1]) - circle[2])

    /** Least squares circle: (x - a)^2 + (y - b)^2 = c^2 is linear in a, b and c^2 - a^2 - b^2. */
    private fun solve(xs: DoubleArray, ys: DoubleArray, idx: IntArray, n: Int): DoubleArray? {
        // Around the mean of the points, for the conditioning of the 3 x 3 system.
        var mx = 0.0
        var my = 0.0
        for (j in 0 until n) {
            mx += xs[idx[j]]
            my += ys[idx[j]]
        }
        mx /= n
        my /= n
        var sxx = 0.0; var sxy = 0.0; var syy = 0.0; var sxz = 0.0; var syz = 0.0; var sz = 0.0
        for (j in 0 until n) {
            val i = idx[j]
            val x = xs[i] - mx
            val y = ys[i] - my
            val z = x * x + y * y
            sxx += x * x; sxy += x * y; syy += y * y; sxz += x * z; syz += y * z; sz += z
        }
        // With centered points the sums of x and y are zero, so a and b come from a 2 x 2 system.
        val det = 4 * (sxx * syy - sxy * sxy)
        if (abs(det) < 1e-9) return null
        val a = (2 * sxz * syy - 2 * syz * sxy) / det
        val b = (2 * syz * sxx - 2 * sxz * sxy) / det
        val c2 = sz / n + a * a + b * b
        if (c2 <= 0) return null
        return doubleArrayOf(a + mx, b + my, sqrt(c2))
    }

    /** Pixels of the disc that are inside the image. */
    fun areaInView(u: Double, v: Double, r: Double, w: Int, h: Int): Double {
        val x0 = max(0, (u - r).toInt() - 1)
        val y0 = max(0, (v - r).toInt() - 1)
        val x1 = minOf(w, (u + r).toInt() + 2)
        val y1 = minOf(h, (v + r).toInt() + 2)
        var n = 0
        for (y in y0 until y1) {
            val dy = y - v
            for (x in x0 until x1) {
                val dx = x - u
                if (dx * dx + dy * dy <= r * r) n++
            }
        }
        return n.toDouble()
    }
}
