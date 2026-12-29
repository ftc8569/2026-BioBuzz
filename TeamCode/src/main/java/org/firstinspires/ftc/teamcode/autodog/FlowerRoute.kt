package org.firstinspires.ftc.teamcode.autodog

import com.pedropathing.api.Paths
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import kotlin.math.abs
import kotlin.math.hypot

/**
 * Keeps the robot itself away from the FLOWERS in an autonomous. (TargetingConfig.keepOut only says
 * which balls are not chased; it does not stop the robot from driving through a FLOWER to another ball.)
 *
 * [clearance] is from a FLOWER's center to the robot's center, in meters; 0 turns it off. A robot
 * that is already closer than that may move away, but no closer. It knows about FLOWERS only: not
 * the HIVE's structure, nor other robots.
 */
class FlowerRoute(
    val clearance: Double,
    /** The robot's center stays in here on a detour, if it starts in here. Tracker frame. */
    private val fence: ChaseArea? = null,
    /** FLOWER centers in the tracker frame, on the FIELD as the autos measure it. */
    private val flowers: List<DoubleArray> = FlowerZones.of(PedroFrame.FIELD_INCHES * FieldFrame.INCH, 0.0),
) {
    /**
     * May the robot at (rx, ry) drive straight at a ball at (bx, by)? Its center stops about
     * [reach] short of the ball, where the intake is.
     */
    fun clearToBall(rx: Double, ry: Double, bx: Double, by: Double, reach: Double): Boolean {
        val d = hypot(bx - rx, by - ry)
        val share = if (d <= reach) 0.0 else (d - reach) / d
        val ex = rx + share * (bx - rx)
        val ey = ry + share * (by - ry)
        return flowers.all { f ->
            segmentDistance(f, rx, ry, ex, ey) >= minOf(clearance, hypot(rx - f[0], ry - f[1])) - EPS
        }
    }

    /**
     * A path between two Pedro poses (inches): the straight line, or a curve around the FLOWER in its
     * way. The heading turns evenly. Of several clear curves it is the shortest; if none is clear, the one that comes closest to it.
     */
    fun path(from: Pose, to: Pose): Path {
        val line = Paths.line(from, to).linear(from, to)
        val direct = shortfall(line, from, to)
        if (direct <= 0.0) return line
        var best = line
        var least = direct
        val size = PedroFrame.FIELD_INCHES * FieldFrame.INCH
        for (f in flowers) {
            // Away from the wall that this FLOWER stands at.
            val toX = size / 2 - f[0]
            val toY = size / 2 - f[1]
            val ux = if (abs(toX) > abs(toY)) Math.signum(toX) else 0.0
            val uy = if (ux == 0.0) Math.signum(toY) else 0.0
            for (step in 0..STEPS) {
                val out = clearance + step * 0.05
                val (vx, vy) = PedroFrame.toPedro(f[0] + ux * out, f[1] + uy * out)
                val candidate = Paths.through(from, Pose(vx, vy, 0.0), to).linear(from, to)
                val miss = shortfall(candidate, from, to)
                if (miss < least || (miss <= 0.0 && candidate.curve.length() < best.curve.length())) {
                    best = candidate
                    least = miss
                }
                if (miss <= 0.0) break
            }
        }
        return best
    }

    /** By how much (m) the path comes too close to a FLOWER or leaves the fence. 0: it is clear. */
    private fun shortfall(path: Path, from: Pose, to: Pose): Double {
        val a = PedroFrame.toTracker(from.x(), from.y(), 0.0)
        val b = PedroFrame.toTracker(to.x(), to.y(), 0.0)
        val allowed = flowers.map { f ->
            minOf(clearance, hypot(a.x - f[0], a.y - f[1]), hypot(b.x - f[0], b.y - f[1])) - EPS
        }
        val area = fence?.takeIf { it.contains(a.x, a.y) && it.contains(b.x, b.y) }
        var worst = 0.0
        for (i in 0..SAMPLES) {
            val p = path.curve.get(i.toDouble() / SAMPLES)
            val x = p.x() * FieldFrame.INCH
            val y = p.y() * FieldFrame.INCH
            flowers.forEachIndexed { k, f -> worst = maxOf(worst, allowed[k] - hypot(x - f[0], y - f[1])) }
            if (area != null) {
                worst = maxOf(worst, maxOf(area.xMin - x, x - area.xMax), maxOf(area.yMin - y, y - area.yMax))
            }
        }
        return worst
    }

    private fun segmentDistance(p: DoubleArray, ax: Double, ay: Double, bx: Double, by: Double): Double {
        val dx = bx - ax
        val dy = by - ay
        val length2 = dx * dx + dy * dy
        val t = if (length2 == 0.0) 0.0 else (((p[0] - ax) * dx + (p[1] - ay) * dy) / length2).coerceIn(0.0, 1.0)
        return hypot(ax + t * dx - p[0], ay + t * dy - p[1])
    }

    private companion object {
        const val EPS = 0.01
        const val SAMPLES = 60
        const val STEPS = 16
    }
}
