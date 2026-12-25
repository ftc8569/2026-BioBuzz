package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.api.Paths
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import dev.nextftc.core.commands.Command
import java.util.function.BooleanSupplier

/**
 * Follows a Pedro path that is built when the command starts, from wherever the robot is then
 * to [target]. FollowPathCommand takes a finished path, which starts at a fixed pose; after a
 * chase the robot is somewhere else. The default path is a straight line that turns evenly
 * from the heading at the start to the target's.
 *
 * A robot already within [closeEnoughInches] of the target follows nothing and is done.
 */
class DriveToPoseCommand @JvmOverloads constructor(
    private val follower: Follower,
    private val target: Pose,
    private val complete: BooleanSupplier = BooleanSupplier { !follower.isBusy },
    private val pathTo: (Pose, Pose) -> Path = { from, to -> Paths.line(from, to).linear(from, to) },
    private val closeEnoughInches: Double = 1.0,
    private val beforeStart: Runnable = Runnable {},
) : Command() {
    private var following = false
    private var started = false
    /** The path being followed, for telemetry and tests. null before start and when none was needed. */
    var path: Path? = null
        private set
    override val isDone: Boolean get() = started && (!following || complete.asBoolean)

    init {
        requires(follower)
    }

    override fun start() {
        beforeStart.run()
        val from = follower.pose()
        following = from.distance(target) > closeEnoughInches
        path = if (following) pathTo(from, target).also(follower::follow) else null
        started = true
    }

    override fun stop(interrupted: Boolean) {
        if (interrupted) follower.stop()
    }
}
