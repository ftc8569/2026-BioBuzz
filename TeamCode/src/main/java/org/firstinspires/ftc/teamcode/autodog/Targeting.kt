package org.firstinspires.ftc.teamcode.autodog

import kotlin.math.hypot

/**
 * What to chase: a memory of the balls on the floor, and the choice of one ball or one
 * group of them. Port of BioBuzzAutoDog/python/autodog/targeting.py; TargetingGoldenTest
 * replays a recorded Python run and checks this file gives the same balls and aims.
 *
 * The tracker follows a ball only while the camera sees it. BallMap remembers each
 * confirmed ball under its own id, so a ball that is hidden for a moment keeps its place,
 * and it is the same ball again when the tracker finds it under a new track id. Selector
 * picks the aim point for the chosen mode, with hysteresis so that the aim does not jump.
 */
enum class ChaseMode(val label: String, val groups: Boolean) {
    BALL("ball", false),
    POLLEN("pollen", false),
    NECTAR("nectar", false),
    GROUP("group", true),
    POLLEN_GROUP("pollen_group", true),
    NECTAR_GROUP("nectar_group", true);

    companion object {
        fun of(label: String): ChaseMode = entries.firstOrNull { it.label == label } ?: BALL
    }
}

class TargetingConfig(
    /** Keep a ball that is outside the camera's view this long (s). */
    var memoryS: Double = 4.0,
    /** Forget a ball that should be in view and is not seen for this long (s). */
    var goneS: Double = 1.5,
    /** A new track this close to a remembered ball is that ball (m). */
    var relinkRadius: Double = 0.25,
    /** Balls with centers closer than this are in one group (m). */
    var groupLink: Double = 0.30,
    /** Balls that make a group. */
    var groupMin: Int = 2,
    /** Beyond this the aim is the group's center; closer, one ball of it (m). */
    var groupRange: Double = 1.0,
    /** Back to the center only beyond groupRange plus this (m). */
    var groupRangeExit: Double = 0.15,
    /** Change the aim only for something closer by this (m). */
    var switchMargin: Double = 0.25,
    /** The NECTAR colors to chase: both, or one alliance's. */
    var nectarColors: Set<Char> = setOf(TrackerConfig.RED_NECTAR, TrackerConfig.BLUE_NECTAR),
    /** Circles (x, y, radius) in the tracker frame whose balls are never chased: the FLOWERS. */
    var keepOut: List<DoubleArray> = emptyList(),
    /** A ball that moves faster than this is not chased until it slows (m/s). 0 turns it off. */
    var maxChaseSpeed: Double = 0.0,
    /** The HIVE frame's bars (xMin, xMax, yMin, yMax, tracker frame, m): a ball behind one is not chased. See [HiveFrame]. */
    var bars: List<DoubleArray> = emptyList(),
    /** A straight drive to a ball must keep this far from every bar (m): the robot's half width and a margin. */
    var barClearance: Double = 0.0,
)

/**
 * Where the FLOWERS stand, from the FIELD CAD: [ALONG] along the wall from the middle of it and
 * [IN] in from the wall's inner face. The four are the same under a quarter turn of the FIELD,
 * so these hold for any frame with its origin at a corner and counterclockwise headings.
 * Port of `flower_zones` in python/autodog/targeting.py.
 */
object FlowerZones {
    const val ALONG = 0.5942
    const val IN = 0.0647

    fun of(fieldSize: Double, radius: Double): List<DoubleArray> {
        val half = fieldSize / 2
        return listOf(
            doubleArrayOf(half - ALONG, fieldSize - IN, radius), doubleArrayOf(half + ALONG, IN, radius),
            doubleArrayOf(IN, half - ALONG, radius), doubleArrayOf(fieldSize - IN, half + ALONG, radius))
    }
}

/** One confirmed track, as the BallMap takes it. */
class TrackState(val id: Int, val x: Double, val y: Double, val vx: Double, val vy: Double, val color: Char?)

class MapBall(
    val id: Int,
    /** null while the tracker does not have it. */
    var trackId: Int?,
    var x: Double,
    var y: Double,
    var vx: Double,
    var vy: Double,
    var color: Char?,
    var seenT: Double,
) {
    val live get() = trackId != null
}

class Aim(
    val x: Double,
    val y: Double,
    val distance: Double,
    /** "ball" or "group". */
    val kind: String,
    /** The ball aimed at, or the group's ball closest to the robot. */
    val ballId: Int,
    /** Balls in the group; 1 for a single ball. */
    val count: Int,
    val color: Char?,
    val members: List<Int>,
)

private fun sameColor(a: Char?, b: Char?) = a == null || b == null || a == b

class BallMap(val cfg: TargetingConfig = TargetingConfig()) {
    var balls: List<MapBall> = emptyList()
        private set
    private var nextId = 1

    /** Takes the confirmed tracks of one frame at time t. Returns the balls, the oldest first. */
    fun update(
        t: Double,
        tracks: List<TrackState>,
        inView: (Double, Double) -> Boolean,
        underRobot: ((Double, Double) -> Boolean)? = null,
    ): List<MapBall> {
        // The tracker already publishes in ID order. Other callers, including
        // the recorded replay, may supply observations in camera order.
        val ordered = if ((1 until tracks.size).all { tracks[it - 1].id <= tracks[it].id }) {
            tracks
        } else {
            tracks.sortedBy { it.id }
        }
        val all = ArrayList<MapBall>(balls.size + ordered.size)
        for (ball in balls) {
            val id = ball.trackId
            if (id != null && ordered.binarySearchBy(id) { it.id } < 0) {
                ball.trackId = null
                ball.vx = 0.0
                ball.vy = 0.0
            }
            all.add(ball)
        }

        for (tr in ordered) {
            val ball = link(all, tr)
            if (ball == null) {
                all.add(MapBall(nextId++, tr.id, tr.x, tr.y, tr.vx, tr.vy, tr.color, t))
                continue
            }
            ball.trackId = tr.id
            ball.x = tr.x
            ball.y = tr.y
            ball.vx = tr.vx
            ball.vy = tr.vy
            ball.seenT = t
            if (tr.color != null) ball.color = tr.color
        }

        val kept = ArrayList<MapBall>(all.size)
        for (b in all) {
            if (!b.live) {
                val age = t - b.seenT
                if (age > cfg.memoryS || (age > cfg.goneS && inView(b.x, b.y))) continue
                if (underRobot != null && underRobot(b.x, b.y)) continue
                // A live ball has moved onto the remembered spot.
                if (all.any { it.live && sameColor(it.color, b.color) &&
                        hypot(it.x - b.x, it.y - b.y) < cfg.relinkRadius }) continue
            }
            kept.add(b)
        }
        balls = kept
        return kept
    }

    /** An exact track always wins, even if a forgotten track is closer. */
    private fun link(all: List<MapBall>, tr: TrackState): MapBall? {
        var best: MapBall? = null
        var radius = cfg.relinkRadius
        for (ball in all) {
            if (ball.trackId == tr.id) return ball
            if (ball.live || !sameColor(ball.color, tr.color)) continue
            val distance = hypot(ball.x - tr.x, ball.y - tr.y)
            if (distance < radius) {
                best = ball
                radius = distance
            }
        }
        return best
    }
}

object Groups {
    /** Single-linkage groups: two balls closer than link are in one group. Each group is in ball order. */
    fun of(balls: List<MapBall>, link: Double): List<List<MapBall>> {
        val root = IntArray(balls.size) { it }
        fun find(start: Int): Int {
            var i = start
            while (root[i] != i) {
                root[i] = root[root[i]]
                i = root[i]
            }
            return i
        }
        for (i in balls.indices) for (j in i + 1 until balls.size) {
            if (hypot(balls[i].x - balls[j].x, balls[i].y - balls[j].y) < link) {
                val a = find(i)
                val b = find(j)
                if (a != b) root[maxOf(a, b)] = minOf(a, b)
            }
        }
        // Each root is its component's first ball, so first encounter is also root order.
        val groups = arrayOfNulls<ArrayList<MapBall>>(balls.size)
        val out = ArrayList<List<MapBall>>()
        for (i in balls.indices) {
            val key = find(i)
            val group = groups[key] ?: ArrayList<MapBall>().also {
                groups[key] = it
                out.add(it)
            }
            group.add(balls[i])
        }
        return out
    }
}

class Selector(val cfg: TargetingConfig = TargetingConfig(), var mode: ChaseMode = ChaseMode.BALL) {
    /** The ball aimed at, or the anchor ball of the group aimed at. */
    var ballId: Int? = null
        private set
    /** In a group mode: near enough to go for single balls. */
    var close = false
        private set

    private fun accepts(color: Char?): Boolean = when (mode) {
        ChaseMode.POLLEN, ChaseMode.POLLEN_GROUP -> color == TrackerConfig.POLLEN
        ChaseMode.NECTAR, ChaseMode.NECTAR_GROUP -> color in cfg.nectarColors
        else -> true
    }

    /** Not at a FLOWER, not flying, and in reach of a robot at (rx, ry) in a straight line that clears the HIVE frame. */
    private fun chaseable(b: MapBall, rx: Double, ry: Double): Boolean {
        if (cfg.maxChaseSpeed > 0 && hypot(b.vx, b.vy) > cfg.maxChaseSpeed) return false
        if (cfg.bars.isNotEmpty() && HiveFrame.blocked(cfg.bars, rx, ry, b.x, b.y, cfg.barClearance)) return false
        return cfg.keepOut.all { hypot(b.x - it[0], b.y - it[1]) > it[2] }
    }

    /** The closest ball, unless the ball aimed at now is within the switch margin of it. */
    private fun nearest(balls: List<MapBall>, rx: Double, ry: Double): Pair<MapBall, Double> {
        var best: MapBall? = null
        var bestD = Double.POSITIVE_INFINITY
        var cur: MapBall? = null
        var curD = Double.POSITIVE_INFINITY
        for (b in balls) {
            val d = hypot(b.x - rx, b.y - ry)
            if (d < bestD) {
                best = b
                bestD = d
            }
            if (b.id == ballId) {
                cur = b
                curD = d
            }
        }
        if (cur != null && curD - bestD <= cfg.switchMargin) return cur to curD
        return best!! to bestD
    }

    /** The aim point for a robot at (rx, ry), or null when there is nothing of the mode's kind. */
    fun select(balls: List<MapBall>, rx: Double, ry: Double): Aim? {
        val pool = balls.filter { accepts(it.color) && chaseable(it, rx, ry) }
        if (pool.isEmpty()) {
            ballId = null
            close = false
            return null
        }
        val groups = if (mode.groups && pool.size >= cfg.groupMin) Groups.of(pool, cfg.groupLink) else emptyList()

        var best: List<MapBall>? = null
        var bestD = Double.POSITIVE_INFINITY
        var cur: List<MapBall>? = null
        var curD = Double.POSITIVE_INFINITY
        for (g in groups) {
            if (g.size < cfg.groupMin) continue
            val d = hypot(g.sumOf { it.x } / g.size - rx, g.sumOf { it.y } / g.size - ry)
            if (d < bestD) {
                best = g
                bestD = d
            }
            if (g.any { it.id == ballId }) {
                cur = g
                curD = d
            }
        }
        if (best == null) {
            val (ball, d) = nearest(pool, rx, ry)
            ballId = ball.id
            close = false
            return Aim(ball.x, ball.y, d, "ball", ball.id, 1, ball.color, listOf(ball.id))
        }
        if (cur != null && curD - bestD <= cfg.switchMargin) {
            best = cur
            bestD = curD
        } else { // a new group
            ballId = null
            close = false
        }
        val group = best
        val members = group.map { it.id }
        val (ball, d) = nearest(group, rx, ry)
        ballId = ball.id
        close = bestD <= cfg.groupRange + (if (close) cfg.groupRangeExit else 0.0)
        if (close) return Aim(ball.x, ball.y, d, "ball", ball.id, group.size, ball.color, members)
        val same = group.all { it.color == group[0].color }
        return Aim(
            group.sumOf { it.x } / group.size, group.sumOf { it.y } / group.size, bestD, "group", ball.id,
            group.size, if (same) group[0].color else null, members)
    }
}

/** Says whether the ball camera would see a ball at a spot on the floor, for BallMap.update. */
class CameraView(
    private val intrinsics: CameraIntrinsics,
    mount: CameraMount,
    private val ballRadius: Double,
    maxRange: Double,
    /** A ball this close to the edge of the image does not count as in view (px). */
    private val marginPx: Double = 40.0,
) {
    private val projector = Projector(intrinsics, mount, ballRadius, maxRange)

    fun sees(pose: TrackerPose, x: Double, y: Double, range: Double): Boolean {
        if (hypot(x - pose.x, y - pose.y) > range) return false
        projector.setPose(pose.x, pose.y, pose.theta)
        val px = projector.fieldToPixel(x, y, ballRadius) ?: return false
        return px[0] > marginPx && px[0] < intrinsics.width - marginPx &&
            px[1] > marginPx && px[1] < intrinsics.height - marginPx
    }
}
