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
 * refreshed. Only balls inside [area] can be the aim.
 */
class PedroDogEyes(
    private val pose: () -> Pose,
    val dog: AutoDogPipeline,
    val area: ChaseArea,
) : ChaseEyes {
    init {
        dog.allowed = { area.contains(it.x, it.y) }
    }

    override fun look(now: Double): ChaseLook {
        val p = pose()
        val (x, y, theta) = PedroFrame.toTracker(p.x(), p.y(), p.heading())
        val target = dog.update(now, x, y, theta)
        return ChaseLook(x, y, theta, target, dog.balls)
    }
}
