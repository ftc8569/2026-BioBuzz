package org.firstinspires.ftc.teamcode.autodog

import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

/**
 * The HIVE frame on the FIELD floor: two bars along y, the outer faces of the two side frames, from
 * the manual (TU15, section 9.6.1, figure 9-8). The base is 49.46 in wide (x) and 38.95 in deep (y),
 * so the bars are at 24.73 in either side of the middle and run 19.475 in either way along it. A robot
 * can drive along y between the bars, not across them. Everything is measured from the middle of the
 * FIELD, as [FlowerZones] is, so it holds for a FIELD of 141.5 or 144 in.
 *
 * Rectangles are (xMin, xMax, yMin, yMax) in whatever unit the caller gives: [bars] scales them. The
 * simulator takes its numbers from here (SimField), so the robot code and the simulator cannot drift apart.
 */
object HiveFrame {
    /** Half the width of the base (x), in. */
    const val HALF_X = 24.73
    /** Half the depth of the base (y), in: each bar's half length. */
    const val HALF_Y = 19.475
    /** GUESS: how thick a bar is, in toward the middle, in. The manual draws the bar, not its thickness. */
    const val BAR = 2.0

    /** The two bars on a FIELD of [fieldSize], in units of [unit] inches each (1 for inches, 0.0254 for meters). */
    fun bars(fieldSize: Double, unit: Double = 1.0): List<DoubleArray> {
        val mid = fieldSize / 2
        val half = HALF_Y * unit
        return listOf(
            doubleArrayOf(mid - HALF_X * unit, mid - (HALF_X - BAR) * unit, mid - half, mid + half),
            doubleArrayOf(mid + (HALF_X - BAR) * unit, mid + HALF_X * unit, mid - half, mid + half))
    }

    /**
     * True when a robot whose center drives straight from (x0, y0) to (x1, y1) comes within [halfWidth]
     * of a bar. A robot that starts closer than that, against a bar, is blocked only when the line takes
     * it closer to that bar than it is: driving away or along it is free.
     */
    fun blocked(bars: List<DoubleArray>, x0: Double, y0: Double, x1: Double, y1: Double, halfWidth: Double): Boolean =
        bars.any { bar ->
            val near = segmentDistance(bar, x0, y0, x1, y1)
            near < halfWidth && near < pointDistance(bar, x0, y0) - 0.05 * halfWidth
        }

    /** [blocked] for the bars of a FIELD of [fieldSize] in units of [unit] inches. */
    fun blocked(fieldSize: Double, unit: Double, x0: Double, y0: Double, x1: Double, y1: Double, halfWidth: Double) =
        blocked(bars(fieldSize, unit), x0, y0, x1, y1, halfWidth)

    /**
     * The waypoints (none, one or two) of the shortest way from (x0, y0) to (x1, y1) that keeps [halfWidth]
     * from every bar: the straight line is none. The way bends only at the bars' corners, held off by
     * [halfWidth] and a little more. If no way is found it is the straight line, which is none.
     */
    fun detour(bars: List<DoubleArray>, x0: Double, y0: Double, x1: Double, y1: Double, halfWidth: Double): List<DoubleArray> {
        if (!blocked(bars, x0, y0, x1, y1, halfWidth)) return emptyList()
        val off = halfWidth * 1.15
        val nodes = ArrayList<DoubleArray>()
        nodes.add(doubleArrayOf(x0, y0))
        nodes.add(doubleArrayOf(x1, y1))
        for (b in bars) for (x in doubleArrayOf(b[0] - off, b[1] + off)) for (y in doubleArrayOf(b[2] - off, b[3] + off)) {
            if (bars.none { inside(it, x, y, halfWidth) }) nodes.add(doubleArrayOf(x, y))
        }
        val n = nodes.size
        val cost = DoubleArray(n) { Double.POSITIVE_INFINITY }
        val from = IntArray(n) { -1 }
        val done = BooleanArray(n)
        cost[0] = 0.0
        while (true) {
            var u = -1
            for (i in 0 until n) if (!done[i] && cost[i] < Double.POSITIVE_INFINITY && (u < 0 || cost[i] < cost[u])) u = i
            if (u < 0 || u == 1) break
            done[u] = true
            for (v in 0 until n) {
                if (done[v]) continue
                val a = nodes[u]
                val b = nodes[v]
                if (blocked(bars, a[0], a[1], b[0], b[1], halfWidth)) continue
                val c = cost[u] + hypot(b[0] - a[0], b[1] - a[1])
                if (c < cost[v]) { cost[v] = c; from[v] = u }
            }
        }
        if (cost[1] == Double.POSITIVE_INFINITY) return emptyList()
        val way = ArrayList<DoubleArray>()
        var i = from[1]
        while (i > 0) { way.add(0, nodes[i]); i = from[i] }
        return way
    }

    private fun inside(bar: DoubleArray, x: Double, y: Double, d: Double) = pointDistance(bar, x, y) < d

    private fun pointDistance(bar: DoubleArray, x: Double, y: Double) =
        hypot(max(0.0, max(bar[0] - x, x - bar[1])), max(0.0, max(bar[2] - y, y - bar[3])))

    private fun distanceToSegment(px: Double, py: Double, x0: Double, y0: Double, x1: Double, y1: Double): Double {
        val dx = x1 - x0
        val dy = y1 - y0
        val len2 = dx * dx + dy * dy
        val t = if (len2 < 1e-12) 0.0 else (((px - x0) * dx + (py - y0) * dy) / len2).coerceIn(0.0, 1.0)
        return hypot(px - (x0 + t * dx), py - (y0 + t * dy))
    }

    /** Shortest distance between a segment and a rectangle; 0 when they touch. */
    private fun segmentDistance(bar: DoubleArray, x0: Double, y0: Double, x1: Double, y1: Double): Double {
        var t0 = 0.0
        var t1 = 1.0
        val d = doubleArrayOf(x1 - x0, y1 - y0)
        val p = doubleArrayOf(x0, y0)
        for (k in 0..1) {
            val lo = bar[2 * k]
            val hi = bar[2 * k + 1]
            if (abs(d[k]) < 1e-12) {
                if (p[k] < lo || p[k] > hi) { t0 = 2.0; break }
            } else {
                val a = (lo - p[k]) / d[k]
                val b = (hi - p[k]) / d[k]
                t0 = max(t0, min(a, b))
                t1 = min(t1, max(a, b))
            }
        }
        if (t0 <= t1) return 0.0
        var best = min(pointDistance(bar, x0, y0), pointDistance(bar, x1, y1))
        for (x in doubleArrayOf(bar[0], bar[1])) for (y in doubleArrayOf(bar[2], bar[3])) {
            best = min(best, distanceToSegment(x, y, x0, y0, x1, y1))
        }
        return best
    }
}
