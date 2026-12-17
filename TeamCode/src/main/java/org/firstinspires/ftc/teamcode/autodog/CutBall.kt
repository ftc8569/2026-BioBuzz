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
        if (xs.isEmpty()) return null
        if (xs.min() > EDGE_PX && ys.min() > EDGE_PX && xs.max() + 1 < w - EDGE_PX && ys.max() + 1 < h - EDGE_PX) {
            return null
        }
        val m = EDGE_PX + 1
        var keep = xs.indices.filter { xs[it] > m && ys[it] > m && xs[it] < w - 1 - m && ys[it] < h - 1 - m }
        var best: DoubleArray? = null
        var rms = 0.0
        repeat(2) { // the second pass leaves out dents: a hole of the ball on its outline, a shadow
            if (keep.size < 8) return null
            val circle = solve(xs, ys, keep) ?: return null
            val off = DoubleArray(keep.size) { abs(hypot(xs[keep[it]] - circle[0], ys[keep[it]] - circle[1]) - circle[2]) }
            rms = sqrt(off.sumOf { it * it } / off.size)
            best = circle
            val sorted = off.sortedArray()
            val n = sorted.size
            val median = if (n % 2 == 1) sorted[n / 2] else 0.5 * (sorted[n / 2 - 1] + sorted[n / 2])
            val limit = max(1.0, 2.0 * median)
            keep = keep.filterIndexed { i, _ -> off[i] <= limit }
        }
        val c = best ?: return null
        if (c[2] < 0.9 * r || c[2] > MAX_GROWTH * r || rms > MAX_RMS * c[2]) return null
        return c
    }

    /** Least squares circle: (x - a)^2 + (y - b)^2 = c^2 is linear in a, b and c^2 - a^2 - b^2. */
    private fun solve(xs: DoubleArray, ys: DoubleArray, idx: List<Int>): DoubleArray? {
        // Around the mean of the points, for the conditioning of the 3 x 3 system.
        val mx = idx.sumOf { xs[it] } / idx.size
        val my = idx.sumOf { ys[it] } / idx.size
        var sxx = 0.0; var sxy = 0.0; var syy = 0.0; var sxz = 0.0; var syz = 0.0; var sz = 0.0
        for (i in idx) {
            val x = xs[i] - mx
            val y = ys[i] - my
            val z = x * x + y * y
            sxx += x * x; sxy += x * y; syy += y * y; sxz += x * z; syz += y * z; sz += z
        }
        // With centered points the sums of x and y are zero, so a and b come from a 2 x 2 system.
        val det = 4 * (sxx * syy - sxy * sxy)
        if (abs(det) < 1e-9) return null
        val a = (2 * sxz * syy - 2 * syz * sxy) * 2 / det / 2
        val b = (2 * syz * sxx - 2 * sxz * sxy) * 2 / det / 2
        val c2 = sz / idx.size + a * a + b * b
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
