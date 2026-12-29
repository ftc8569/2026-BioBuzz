package org.firstinspires.ftc.teamcode.autodog

import com.pedropathing.math.Pose

/** What a chase knows in one loop: where the robot is, what to drive at, and the balls on the map. Tracker frame, m. */
class ChaseLook(val x: Double, val y: Double, val theta: Double, val aim: Aim?, val balls: List<MapBall>)

/** Looks once per loop. Calling it more than once in a loop is harmless. */
fun interface ChaseEyes {
    /** [now] is on the System.nanoTime clock, in seconds. */
    fun look(now: Double): ChaseLook
}

/**
 * The eyes of a chase inside a Pedro autonomous. The pose is the follower's, which the auto has
 * given in Pedro's corner-origin inches (see [PedroFrame]) and which `follower.update()` has just
 * refreshed. Only balls inside [area] that the robot can drive straight at without touching a
 * FLOWER or the HIVE's frame (see [FlowerRoute]) can be the aim.
 */
class PedroDogEyes(
    private val pose: () -> Pose,
    val dog: AutoDogPipeline,
    val area: ChaseArea,
    private val route: FlowerRoute? = null,
    /** From the robot's center to the intake mouth (m). */
    private val reach: () -> Double = { AutoDogTuning.intakeOffset },
) : ChaseEyes {
    private var rx = 0.0
    private var ry = 0.0

    init {
        dog.allowed = { area.contains(it.x, it.y) && clear(it.x, it.y) }
    }

    private fun clear(x: Double, y: Double) = route == null || route.clearToBall(rx, ry, x, y, reach())

    override fun look(now: Double): ChaseLook {
        val p = pose()
        val t = PedroFrame.toTracker(p.x(), p.y(), p.heading())
        rx = t.x
        ry = t.y
        // A group is aimed at by its center, which can be blocked when none of its balls is.
        val aim = dog.update(now, t.x, t.y, t.theta)?.takeIf { clear(it.x, it.y) }
        return ChaseLook(t.x, t.y, t.theta, aim, dog.balls)
    }
}
