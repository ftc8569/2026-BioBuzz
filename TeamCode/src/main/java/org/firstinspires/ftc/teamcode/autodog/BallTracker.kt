package org.firstinspires.ftc.teamcode.autodog

import org.firstinspires.ftc.teamcode.wrapAngle
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/** One ball seen in a frame: its pixel center and color ('Y', 'R', 'B', or null). */
/** [radius] is the blob's, in pixels; 0 when the detector does not say. */
data class PixelDetection(val u: Double, val v: Double, val color: Char? = null, val radius: Double = 0.0)

/** Robot pose in the tracker field frame. */
data class TrackerPose(val x: Double, val y: Double, val theta: Double)

/** The ball to chase, predicted to the query time. */
class ChaseTarget(
    val trackId: Int,
    val t: Double,
    val x: Double,
    val y: Double,
    val vx: Double,
    val vy: Double,
    val color: Char?,
    /** From the robot center at the query time (m). */
    val distance: Double,
)

/** RAISED: too big for a ball on the floor at that spot, so it is in the air, on a robot or in the HIVE. */
enum class Rejection { PROJECTION, FIELD, RAMP, ROBOT, RAISED }

class TickResult(val t: Double, val pose: TrackerPose?) {
    internal var footprint: List<DoubleArray> = emptyList()
    val accepted = ArrayList<Projection>()
    val rejected = IntArray(Rejection.entries.size)
    var matches = 0
    var spawned = 0
    var deleted = 0
    var target: ChaseTarget? = null
}

/**
 * Recent robot poses, interpolated to a frame's capture time. Port of PoseBuffer in
 * python/autodog/timesync.py (design doc 2.8). Times are any one monotonic clock.
 */
class PoseBuffer(private val capacity: Int = 500, private val maxExtrapolation: Double = 0.05) {
    private class Sample(val t: Double, val x: Double, val y: Double, val theta: Double)

    private val samples = ArrayDeque<Sample>()

    val size: Int get() = samples.size

    /** Appends a pose. Samples that are not newer than the last one are dropped. */
    fun add(t: Double, x: Double, y: Double, theta: Double) {
        if (samples.isNotEmpty() && t <= samples.last().t) return
        if (samples.size == capacity) samples.removeFirst()
        samples.addLast(Sample(t, x, y, theta))
    }

    fun latest(): TrackerPose? = samples.lastOrNull()?.let { TrackerPose(it.x, it.y, it.theta) }

    /**
     * Pose at time t, or null when the buffer cannot answer: empty, t older than
     * everything held, or t more than maxExtrapolation past the newest sample.
     * Between samples it interpolates (heading the short way around). Just past the
     * newest sample it extrapolates along the last two, because holding the newest
     * pose would lag a turning robot and smear every ball sideways.
     */
    fun at(t: Double): TrackerPose? {
        if (samples.isEmpty()) return null
        if (t < samples.first().t) return null
        val a: Sample
        val b: Sample
        if (t >= samples.last().t) {
            if (t - samples.last().t > maxExtrapolation) return null
            if (samples.size == 1) return latest()
            a = samples[samples.size - 2]
            b = samples[samples.size - 1]
        } else {
            // first index whose time is greater than t
            var lo = 0
            var hi = samples.size
            while (lo < hi) {
                val mid = (lo + hi) ushr 1
                if (samples[mid].t <= t) lo = mid + 1 else hi = mid
            }
            a = samples[lo - 1]
            b = samples[lo]
        }
        val u = (t - a.t) / (b.t - a.t)
        val dth = wrapAngle(b.theta - a.theta)
        return TrackerPose(a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), wrapAngle(a.theta + u * dth))
    }

}

/** Gates applied to a projected detection in field coordinates (design doc 2.5). */
object Gating {
    /** Even-odd rule. poly is a list of [x, y] vertices. */
    fun pointInPolygon(x: Double, y: Double, poly: List<DoubleArray>): Boolean {
        var inside = false
        val n = poly.size
        for (i in 0 until n) {
            val x1 = poly[i][0]
            val y1 = poly[i][1]
            val x2 = poly[(i + 1) % n][0]
            val y2 = poly[(i + 1) % n][1]
            if ((y1 > y) != (y2 > y)) {
                val xCross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
                if (x < xCross) inside = !inside
            }
        }
        return inside
    }

    fun distanceToPolygonEdge(x: Double, y: Double, poly: List<DoubleArray>): Double {
        var best = Double.POSITIVE_INFINITY
        val n = poly.size
        for (i in 0 until n) {
            val ax = poly[i][0]
            val ay = poly[i][1]
            val dx = poly[(i + 1) % n][0] - ax
            val dy = poly[(i + 1) % n][1] - ay
            val seg2 = dx * dx + dy * dy
            val t = if (seg2 == 0.0) 0.0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg2))
            best = min(best, hypot(x - (ax + t * dx), y - (ay + t * dy)))
        }
        return best
    }

    /** Inside poly grown outward by margin. */
    fun inExpandedPolygon(x: Double, y: Double, poly: List<DoubleArray>, margin: Double) =
        pointInPolygon(x, y, poly) || (margin > 0 && distanceToPolygonEdge(x, y, poly) <= margin)

    /** The robot footprint rectangle in the field frame. */
    fun robotFootprint(cfg: TrackerConfig, pose: TrackerPose): List<DoubleArray> {
        val (xMin, xMax, yMin, yMax) = cfg.robotFootprint
        val c = cos(pose.theta)
        val s = sin(pose.theta)
        fun corner(px: Double, py: Double) =
            doubleArrayOf(pose.x + c * px - s * py, pose.y + s * px + c * py)
        return listOf(corner(xMin, yMin), corner(xMax, yMin), corner(xMax, yMax), corner(xMin, yMax))
    }

    /** Null when the point passes every gate, else the gate it failed. */
    fun gate(x: Double, y: Double, cfg: TrackerConfig, pose: TrackerPose): Rejection? =
        gate(x, y, cfg, robotFootprint(cfg, pose))

    internal fun gate(x: Double, y: Double, cfg: TrackerConfig, footprint: List<DoubleArray>): Rejection? {
        val m = cfg.fieldMargin
        if (cfg.gateField && !(x >= m && x <= cfg.fieldWidth - m && y >= m && y <= cfg.fieldHeight - m)) {
            return Rejection.FIELD
        }
        for (poly in cfg.rampPolygons) {
            if (inExpandedPolygon(x, y, poly, cfg.rampMargin)) return Rejection.RAMP
        }
        if (pointInPolygon(x, y, footprint)) return Rejection.ROBOT
        return null
    }
}

/**
 * The per-frame tracker tick and target selection. Port of
 * python/autodog/tracker.py (design doc 2.9); BallTrackerGoldenTest replays a
 * recorded Python run and checks this class produces the same tracks and targets.
 * Not thread safe: call everything from the OpMode loop.
 */
class BallTracker(
    private val intrinsics: CameraIntrinsics,
    private val mount: CameraMount,
    val cfg: TrackerConfig = TrackerConfig.biobuzz(),
    val poses: PoseBuffer = PoseBuffer(),
) {
    private val projector = Projector(intrinsics, mount, cfg.ballRadius, cfg.maxRange)
    private var nextId = 1
    var tracks: List<BallTrack> = emptyList()
        private set
    var targetId: Int? = null
        private set

    /** Track IDs increase monotonically and surviving tracks keep their original order. */
    fun colorOf(trackId: Int): Char? {
        val index = tracks.binarySearchBy(trackId) { it.id }
        return if (index < 0) null else tracks[index].color
    }

    fun confirmedTracks(): List<BallTrack> = tracks.filter { it.confirmed(cfg.confirmHits) }

    /** Radius in pixels of a ball of radius [ballR] on the floor that is seen at (u, v), [range] along the ray. */
    fun expectedRadius(ballR: Double, u: Double, v: Double, range: Double): Double {
        val f = intrinsics.fx
        val x = (u - intrinsics.cx) / f
        val y = (v - intrinsics.cy) / f
        // A sphere off the lens axis images as an ellipse whose long half-axis is f R / (range cos^2 angle).
        return f * ballR * (1.0 + x * x + y * y) / range
    }

    /**
     * Processes one frame captured at time t. pose is the robot pose at capture;
     * when omitted it is looked up in the pose buffer.
     */
    fun tick(t: Double, detections: List<PixelDetection>, pose: TrackerPose? = poses.at(t)): TickResult {
        val result = TickResult(t, pose)
        for (track in tracks) track.predict(t, cfg.accelSigma)
        // Without a trustworthy capture pose we only coast. A missing pose
        // cannot confirm a ball, count as a miss, or remove an existing track.
        if (pose != null) {
            result.footprint = Gating.robotFootprint(cfg, pose)
            projector.setPose(pose.x, pose.y, pose.theta)
            observe(detections, result)
            associate(result)
        }
        result.target = target(t, pose)
        return result
    }

    private fun observe(detections: List<PixelDetection>, tick: TickResult) {
        for (det in detections) {
            val radius = det.color?.let { cfg.ballRadii[it] } ?: cfg.ballRadius
            val p = projector.project(det, radius, cfg)
            if (p == null) {
                tick.rejected[Rejection.PROJECTION.ordinal]++
                continue
            }
            val rejected = if (cfg.maxSizeRatio > 0 &&
                det.radius > cfg.maxSizeRatio * expectedRadius(radius, det.u, det.v, p.range)
            ) Rejection.RAISED else Gating.gate(p.x, p.y, cfg, tick.footprint)
            if (rejected == null) tick.accepted.add(p) else tick.rejected[rejected.ordinal]++
        }
    }

    private class Match(val cost: Double, val track: Int, val detection: Int)

    private fun associate(tick: TickResult) {
        val seen = tick.accepted
        val candidates = ArrayList<Match>(seen.size)
        for (i in tracks.indices) for (j in seen.indices) {
            val p = seen[j]
            val cost = tracks[i].mahalanobis2(p.x, p.y, p.cov)
            if (cost <= cfg.gateChi2) candidates.add(Match(cost, i, j))
        }
        // Stable sorting breaks ties in track order, then detection order.
        candidates.sortBy { it.cost }
        val used = BooleanArray(tracks.size)
        val claimed = BooleanArray(seen.size)
        for (pair in candidates) {
            if (used[pair.track] || claimed[pair.detection]) continue
            used[pair.track] = true
            claimed[pair.detection] = true
            val track = tracks[pair.track]
            val p = seen[pair.detection]
            track.update(p.x, p.y, p.cov)
            track.vote(p.color)
            tick.matches++
        }

        val survivors = ArrayList<BallTrack>(tracks.size + seen.size - tick.matches)
        fun retain(track: BallTrack) {
            val limit = if (track.confirmed(cfg.confirmHits)) cfg.maxFramesUnseen else cfg.tentativeMaxFramesUnseen
            val lost = track.framesUnseen > limit || track.positionTrace > cfg.maxPositionTrace
            val taken = cfg.dropTracksUnderRobot && Gating.pointInPolygon(track.x[0], track.x[1], tick.footprint)
            if (lost || taken) tick.deleted++ else survivors.add(track)
        }
        for (i in tracks.indices) {
            val track = tracks[i]
            track.ageFrames++
            if (!used[i]) track.framesUnseen++
            retain(track)
        }
        for (j in seen.indices) {
            if (claimed[j]) continue
            val p = seen[j]
            val track = BallTrack(nextId++, p.x, p.y, p.cov, tick.t, cfg.initVelocityVar)
            track.vote(p.color)
            retain(track)
            tick.spawned++
        }
        tracks = survivors
    }

    /**
     * The closest confirmed track with switch hysteresis. Only the mean is
     * needed here, even when the control loop asks for a future timestamp.
     */
    fun target(t: Double, pose: TrackerPose? = null, color: Char? = null): ChaseTarget? {
        val robot = pose ?: poses.at(t) ?: poses.latest() ?: return null
        var best: BallTrack? = null
        var nearest = Double.POSITIVE_INFINITY
        var current: BallTrack? = null
        var currentDistance = Double.POSITIVE_INFINITY
        for (track in tracks) {
            if (!track.confirmed(cfg.confirmHits) || (color != null && track.color != color)) continue
            val distance = hypot(track.xAt(t) - robot.x, track.yAt(t) - robot.y)
            if (distance < nearest) {
                best = track
                nearest = distance
            }
            if (track.id == targetId) {
                current = track
                currentDistance = distance
            }
        }
        if (current != null && currentDistance - nearest <= cfg.targetSwitchMargin) {
            best = current
            nearest = currentDistance
        }
        targetId = best?.id
        val chosen = best ?: return null
        return ChaseTarget(chosen.id, t, chosen.xAt(t), chosen.yAt(t), chosen.x[2], chosen.x[3], chosen.color, nearest)
    }
}
