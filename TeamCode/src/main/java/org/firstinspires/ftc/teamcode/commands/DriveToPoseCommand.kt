package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.api.Paths
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.autodog.HiveFrame
import java.util.function.BooleanSupplier
import java.util.function.LongSupplier
import kotlin.math.abs

/**
 * Follows a Pedro path that is built when the command starts, from wherever the robot is then
 * to [target]. FollowPathCommand takes a finished path, which starts at a fixed pose; after a
 * chase the robot is somewhere else. The default path is a straight line that turns evenly
 * from the heading at the start to the target's.
 *
 * A robot already within [closeEnoughInches] of the target follows nothing and is done.
 *
 * A drive that is blocked must not push for the rest of the period: while the follower is busy and
 * the robot is more than [settleInches] from the target, a robot that has moved less than [stallInches]
 * (and turned less than [stallDegrees]) for [stallS] makes the command finish and stop the follower.
 * [blocked] says so afterwards. [nanoTime] is the clock.
 */
class DriveToPoseCommand @JvmOverloads constructor(
    private val follower: Follower,
    private val target: Pose,
    private val complete: BooleanSupplier = BooleanSupplier { !follower.isBusy },
    private val pathTo: (Pose, Pose) -> Path = { from, to -> Paths.line(from, to).linear(from, to) },
    private val closeEnoughInches: Double = 1.0,
    private val beforeStart: Runnable = Runnable {},
    private val nanoTime: LongSupplier = LongSupplier(System::nanoTime),
    private val stallS: Double = 2.0,
    private val stallInches: Double = 1.0,
    private val stallDegrees: Double = 5.0,
    private val settleInches: Double = 3.0,
) : Command() {
    private enum class State { PENDING, AT_TARGET, FOLLOWING, BLOCKED }
    private var state = State.PENDING
    private var restAt = Double.NaN
    private var rest = Pose.zero()
    /** True when the drive ended because the robot was not getting anywhere. */
    val blocked: Boolean get() = state == State.BLOCKED
    /** The path being followed, for telemetry and tests. null before start and when none was needed. */
    var path: Path? = null
        private set
    override val isDone: Boolean get() = when (state) {
        State.PENDING -> false
        State.FOLLOWING -> complete.asBoolean
        State.AT_TARGET, State.BLOCKED -> true
    }

    init {
        requires(follower)
    }

    override fun start() {
        beforeStart.run()
        val from = follower.pose()
        path = if (from.distance(target) > closeEnoughInches) pathTo(from, target).also(follower::follow) else null
        state = if (path == null) State.AT_TARGET else State.FOLLOWING
        restAt = Double.NaN
    }

    override fun update() {
        if (state != State.FOLLOWING || complete.asBoolean) return
        val now = nanoTime.asLong / 1e9
        val at = follower.pose()
        val moved = at.distance(rest) > stallInches || abs(angleBetween(at.heading(), rest.heading())) > Math.toRadians(stallDegrees)
        if (restAt.isNaN() || moved || at.distance(target) <= settleInches) {
            restAt = now
            rest = at
        }
        if (stallS > 0 && now - restAt >= stallS) state = State.BLOCKED
    }

    override fun stop(interrupted: Boolean) {
        if (interrupted || blocked) follower.stop()
    }

    private fun angleBetween(a: Double, b: Double): Double {
        var d = (a - b) % (2 * Math.PI)
        if (d > Math.PI) d -= 2 * Math.PI
        if (d < -Math.PI) d += 2 * Math.PI
        return d
    }
}

/**
 * A path from [from] to [to] that keeps a robot [clearanceInches] from the bars of the HIVE frame:
 * the straight line of DriveToPoseCommand when that is free, otherwise lines through one or two
 * waypoints. The FIELD is [fieldInches] square and the frame is measured from its middle. The heading
 * turns evenly over the whole way.
 */
fun pathAroundFrame(from: Pose, to: Pose, clearanceInches: Double, fieldInches: Double): Path {
    val bars = HiveFrame.bars(fieldInches)
    val way = HiveFrame.detour(bars, from.x(), from.y(), to.x(), to.y(), clearanceInches)
    if (way.isEmpty()) return Paths.line(from, to).linear(from, to)
    val points = listOf(from) + way.map { Pose(it[0], it[1], from.heading()) } + to
    val lines = points.zipWithNext { a, b -> Paths.line(a, b) }
    return Paths.path(*lines.toTypedArray()).linear(from, to)
}
