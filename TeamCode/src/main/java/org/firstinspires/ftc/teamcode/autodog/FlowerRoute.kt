package org.firstinspires.ftc.teamcode.autodog

import com.pedropathing.api.Paths
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import kotlin.math.hypot

/**
 * Where the HIVE stands on the floor, from the FIELD CAD: two side frames, each a straight wall
 * for a robot, [OFF] to the red and to the blue side of the FIELD's center and reaching [HALF]
 * to both sides of it. The rest of the HIVE hangs 0.78 m above the floor or higher.
 */
object HiveFrame {
    const val OFF = 0.60
    const val HALF = 0.50
}

/**
 * Keeps the robot itself away from the FLOWERS and the HIVE's side frames in an autonomous.
 * (TargetingConfig.keepOut only says which balls are not chased; it does not stop the robot from
 * driving through a FLOWER to another ball.)
 *
 * [clearance] is from a FLOWER's center and [hiveClearance] from a side frame to the robot's center,
 * in meters; 0 turns either off. A robot that is already closer than that may move away, but no
 * closer. It does not know other robots.
 */
class FlowerRoute(
    val clearance: Double,
    /** The robot's center stays in here on a detour, if it starts in here. Tracker frame. */
    private val fence: ChaseArea? = null,
    val hiveClearance: Double = 0.0,
) {
    /** Something on the floor from a to b (the same point for a FLOWER), and the ways around it: from where, to which side. */
    private class Obstacle(
        val ax: Double, val ay: Double, val bx: Double, val by: Double, val clearance: Double, val ways: List<DoubleArray>,
    ) {
        fun distance(x: Double, y: Double) = pointToSegment(x, y, ax, ay, bx, by)

        fun distance(x1: Double, y1: Double, x2: Double, y2: Double): Double {
            fun side(px: Double, py: Double, qx: Double, qy: Double, rx: Double, ry: Double) =
                (qx - px) * (ry - py) - (qy - py) * (rx - px)
            val crosses = side(ax, ay, bx, by, x1, y1) * side(ax, ay, bx, by, x2, y2) < 0 &&
                side(x1, y1, x2, y2, ax, ay) * side(x1, y1, x2, y2, bx, by) < 0
            if (crosses) return 0.0
            return minOf(
                minOf(distance(x1, y1), distance(x2, y2)),
                minOf(pointToSegment(ax, ay, x1, y1, x2, y2), pointToSegment(bx, by, x1, y1, x2, y2)))
        }
    }

    // On the FIELD as the autos measure it.
    private val obstacles: List<Obstacle> = run {
        val size = PedroFrame.FIELD_INCHES * FieldFrame.INCH
        val mid = size / 2
        val flowers = FlowerZones.of(size, 0.0).map { (x, y) ->
            // Away from the wall that this FLOWER stands at.
            val alongX = kotlin.math.abs(mid - x) > kotlin.math.abs(mid - y)
            val ux = if (alongX) Math.signum(mid - x) else 0.0
            val uy = if (alongX) 0.0 else Math.signum(mid - y)
            Obstacle(x, y, x, y, clearance, listOf(doubleArrayOf(x, y, ux, uy)))
        }
        val frames = listOf(-1.0, 1.0).map { s ->
            val x = mid + s * HiveFrame.OFF
            val low = mid - HiveFrame.HALF
            val high = mid + HiveFrame.HALF
            Obstacle(x, low, x, high, hiveClearance, listOf(
                doubleArrayOf(x, low, 0.0, -1.0), doubleArrayOf(x, high, 0.0, 1.0), doubleArrayOf(x, mid, s, 0.0),
                doubleArrayOf(x, low, s * DIAGONAL, -DIAGONAL), doubleArrayOf(x, high, s * DIAGONAL, DIAGONAL)))
        }
        (flowers + frames).filter { it.clearance > 0.0 }
    }

    /**
     * May the robot at (rx, ry) drive straight at a ball at (bx, by)? Its center stops about
     * [reach] short of the ball, where the intake is.
     */
    fun clearToBall(rx: Double, ry: Double, bx: Double, by: Double, reach: Double): Boolean {
        val d = hypot(bx - rx, by - ry)
        val share = if (d <= reach) 0.0 else (d - reach) / d
        val ex = rx + share * (bx - rx)
        val ey = ry + share * (by - ry)
        return obstacles.all { it.distance(rx, ry, ex, ey) >= minOf(it.clearance, it.distance(rx, ry)) - EPS }
    }

    /**
     * A path between two Pedro poses (inches): the straight line, or a curve around what is in its
     * way. The heading turns evenly. Of several clear curves it is the shortest; if none is clear,
     * the one that comes closest to it.
     */
    fun path(from: Pose, to: Pose): Path {
        val line = Paths.line(from, to).linear(from, to)
        val direct = shortfall(line, from, to)
        if (direct <= 0.0) return line
        var best = line
        var least = direct
        val a = PedroFrame.toTracker(from.x(), from.y(), 0.0)
        val b = PedroFrame.toTracker(to.x(), to.y(), 0.0)
        val area = fence?.takeIf { it.contains(a.x, a.y) && it.contains(b.x, b.y) }
        // Null for a bend outside the fence: building a curve is slow, and the robot's loop waits for this.
        fun via(way: DoubleArray, out: Double): Pose? {
            val x = way[0] + way[2] * out
            val y = way[1] + way[3] * out
            if (area != null && !area.contains(x, y)) return null
            val (vx, vy) = PedroFrame.toPedro(x, y)
            return Pose(vx, vy, 0.0)
        }
        fun attempt(o: Obstacle, first: DoubleArray, second: DoubleArray?) {
            for (step in 0..STEPS) {
                val out = o.clearance + step * 0.1
                val one = via(first, out) ?: return
                val two = if (second == null) null else via(second, out) ?: return
                val candidate = (if (two == null) Paths.through(from, one, to)
                    else Paths.through(from, one, two, to)).linear(from, to)
                val miss = shortfall(candidate, from, to)
                if (miss < least || (miss <= 0.0 && candidate.curve.length() < best.curve.length())) {
                    best = candidate
                    least = miss
                }
                if (miss <= 0.0) return
            }
        }
        for (o in obstacles) for (way in o.ways) attempt(o, way, null)
        // From close behind the end of a side frame it takes two bends: past that end, then along its side.
        if (least > 0.0) {
            for (o in obstacles) for (first in o.ways) for (second in o.ways) {
                if (first !== second && least > 0.0) attempt(o, first, second)
            }
        }
        return best
    }

    /** By how much (m) the path comes too close to an obstacle or leaves the fence. 0: it is clear. */
    private fun shortfall(path: Path, from: Pose, to: Pose): Double {
        val a = PedroFrame.toTracker(from.x(), from.y(), 0.0)
        val b = PedroFrame.toTracker(to.x(), to.y(), 0.0)
        val allowed = obstacles.map { minOf(it.clearance, it.distance(a.x, a.y), it.distance(b.x, b.y)) - EPS }
        val area = fence?.takeIf { it.contains(a.x, a.y) && it.contains(b.x, b.y) }
        var worst = 0.0
        for (i in 0..SAMPLES) {
            val p = path.curve.get(i.toDouble() / SAMPLES)
            val x = p.x() * FieldFrame.INCH
            val y = p.y() * FieldFrame.INCH
            obstacles.forEachIndexed { k, o -> worst = maxOf(worst, allowed[k] - o.distance(x, y)) }
            if (area != null) {
                worst = maxOf(worst, maxOf(area.xMin - x, x - area.xMax), maxOf(area.yMin - y, y - area.yMax))
            }
        }
        return worst
    }

    private companion object {
        const val EPS = 0.01
        const val SAMPLES = 60
        const val STEPS = 8
        const val DIAGONAL = 0.7071

        fun pointToSegment(px: Double, py: Double, ax: Double, ay: Double, bx: Double, by: Double): Double {
            val dx = bx - ax
            val dy = by - ay
            val length2 = dx * dx + dy * dy
            val t = if (length2 == 0.0) 0.0 else (((px - ax) * dx + (py - ay) * dy) / length2).coerceIn(0.0, 1.0)
            return hypot(ax + t * dx - px, ay + t * dy - py)
        }
    }
}
