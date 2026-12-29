package org.firstinspires.ftc.teamcode.autodog

import kotlin.math.IEEErem
import kotlin.math.abs
import kotlin.math.hypot

/**
 * The limits of a chase inside an autonomous routine, and the decisions that keep it inside
 * them. Nothing here touches the robot, so all of it is tested on a laptop.
 *
 * Frames: the autos give Pedro its poses in inches from a FIELD corner (PoseFactory, x and y
 * from 0 to 141.5), with counterclockwise headings. The tracker's frame is meters from a FIELD
 * corner with counterclockwise headings. They differ by the unit only. That is not what the
 * auto dog TeleOps do: they set the Pinpoint to the team's center-origin frame and shift by half
 * a FIELD (FieldFrame.inchesToTracker).
 */
object PedroFrame {
    /** Side of the FIELD as the autos mirror it for the blue alliance (PreloadParkAuto), in inches. */
    const val FIELD_INCHES = 141.5

    /** A Pedro pose of an auto (inches, corner origin) in the tracker frame (meters, corner origin). */
    fun toTracker(xInches: Double, yInches: Double, heading: Double) =
        TrackerPose(xInches * FieldFrame.INCH, yInches * FieldFrame.INCH, heading)

    fun toPedro(x: Double, y: Double): Pair<Double, Double> = Pair(x / FieldFrame.INCH, y / FieldFrame.INCH)
}

/** A rectangle on the FIELD floor in the tracker frame (m). */
class ChaseArea(val xMin: Double, val xMax: Double, val yMin: Double, val yMax: Double) {
    init {
        require(xMin < xMax && yMin < yMax) { "empty chase area" }
    }

    fun contains(x: Double, y: Double) = x in xMin..xMax && y in yMin..yMax

    /** The same rectangle, larger by [m] on every side. */
    fun grownBy(m: Double) = ChaseArea(xMin - m, xMax + m, yMin - m, yMax + m)

    override fun toString() = "x %.2f to %.2f, y %.2f to %.2f m".format(xMin, xMax, yMin, yMax)

    companion object {
        /**
         * The alliance's own half of the FIELD, less a margin. In the team's autos red starts
         * and parks at Pedro x below the middle (58.5 and 11.3 of 141.5 in) and blue is that
         * turned half a turn, so red's half is the low-x half and blue's the high-x half.
         * [centerMargin] keeps balls near the center line out: the robot would reach over it.
         */
        fun ownHalf(blue: Boolean, centerMargin: Double = 0.30, wallMargin: Double = 0.15): ChaseArea {
            val size = PedroFrame.FIELD_INCHES * FieldFrame.INCH
            val mid = size / 2
            return if (blue) {
                ChaseArea(mid + centerMargin, size - wallMargin, wallMargin, size - wallMargin)
            } else {
                ChaseArea(wallMargin, mid - centerMargin, wallMargin, size - wallMargin)
            }
        }
    }
}

/** Every limit of one chase. Times in seconds, distances in meters. */
class ChaseLimits(
    /** Only balls in here are chased. */
    val area: ChaseArea,
    /** The chase ends after this long, whatever it is doing. */
    val budgetS: Double = 8.0,
    /** The chase ends once this many balls were collected. 0: no limit. */
    val maxBalls: Int = 3,
    /** The chase ends when there was nothing to chase for this long. */
    val noBallS: Double = 2.0,
    /** The chase ends when the robot's center is farther than this outside [area]. */
    val robotSlack: Double = 0.15,
    /** A chased ball this close to the robot's center counts as at the intake. */
    val pickupDistance: Double = 0.35,
    /** Turn rate while there is nothing to chase (the chase controller's units). 0: stand still. */
    val searchTurn: Double = 0.25,
    /** The chase ends when it drives at a ball and the robot has not moved [stallMove] for this long. 0: never. */
    val stallS: Double = 1.5,
    /** Less than this much movement (m) of the robot, and less than [stallTurn] of turning, is no movement. */
    val stallMove: Double = 0.05,
    /** Turning by this much (rad) is movement too: the robot may turn on the spot to face a ball. */
    val stallTurn: Double = 0.15,
    /** The chase commands power when its forward or strafe power is above this, or its turn power. */
    val stallPower: Double = 0.1,
) {
    init {
        require(budgetS >= 0 && noBallS > 0 && robotSlack >= 0 && pickupDistance > 0 && maxBalls >= 0 && stallS >= 0)
    }

    /** Where the robot itself may be. */
    val robotArea = area.grownBy(robotSlack)
}

/** Why a chase ended. */
enum class ChaseEnd(val label: String) {
    RUNNING("chasing"),
    OUT_OF_TIME("time budget used up"),
    ENOUGH_BALLS("enough balls collected"),
    NOTHING_TO_CHASE("nothing to chase"),
    LEFT_AREA("robot left its area"),
    STALLED("robot blocked"),
}

object ChaseBudget {
    /**
     * Seconds a chase may take when it starts [elapsedS] into a period of [periodS] and
     * [reserveS] must be left for what comes after it (the drive to the parking spot).
     * Never more than [mostS], never less than 0.
     */
    fun forPeriod(elapsedS: Double, reserveS: Double, mostS: Double, periodS: Double = 30.0): Double =
        (periodS - elapsedS - reserveS).coerceIn(0.0, maxOf(0.0, mostS))
}

/**
 * Counts collected balls without a sensor. The intake and the hopper report nothing, so a ball
 * counts as collected when it was within pickup distance of the robot and is then gone from
 * the ball map (the map drops a ball that is under the robot, or that should be in view and is
 * not). A ball that the robot drives away from again does not count.
 *
 * It counts a ball that was knocked away at the intake, and misses one swept up from the side
 * that was never the nearest. Treat the number as an estimate.
 */
class PickupCounter(private val pickupDistance: Double) {
    var collected = 0
        private set
    private val atIntake = HashSet<Int>()

    internal fun reset() {
        atIntake.clear()
        collected = 0
    }

    fun update(rx: Double, ry: Double, balls: List<MapBall>) {
        val pending = atIntake.iterator()
        while (pending.hasNext()) {
            val id = pending.next()
            val ball = balls.firstOrNull { it.id == id }
            if (ball == null) {
                collected++
                pending.remove()
            } else if (hypot(ball.x - rx, ball.y - ry) > 2 * pickupDistance) {
                pending.remove()
            }
        }
        for (ball in balls) {
            if (hypot(ball.x - rx, ball.y - ry) <= pickupDistance) atIntake.add(ball.id)
        }
    }
}

/**
 * Notices a ball that is pushed instead of collected: the same ball stays within [distance] (m) of the
 * robot's center for [seconds], as when the robot is full. The robot has no sensor that counts balls.
 * Once [pushing], it stays so until [reset]. [seconds] 0 turns it off.
 */
class PushWatch(private val distance: Double, private val seconds: Double) {
    var pushing = false
        private set
    private var ballId: Int? = null
    private var since = 0.0

    fun reset() {
        pushing = false
        ballId = null
    }

    /** Call once per loop of the chase with the ball it drives at. A loop without one ([ballId] null) changes nothing. */
    fun update(now: Double, ballId: Int?, ballDistance: Double): Boolean {
        if (pushing || seconds <= 0 || ballId == null) return pushing
        if (ballDistance > distance) {
            this.ballId = null
        } else if (ballId != this.ballId) {
            this.ballId = ballId
            since = now
        } else {
            pushing = now - since >= seconds
        }
        return pushing
    }
}

/** Decides, once per loop, whether a chase goes on. Start it, then call [step]. */
class ChaseSession(val limits: ChaseLimits, budgetS: Double = limits.budgetS) {
    val budgetS = budgetS.coerceAtLeast(0.0)
    val pickups = PickupCounter(limits.pickupDistance)
    var end = ChaseEnd.RUNNING
        private set
    private var startedAt = Double.NaN
    private var lastAimAt = Double.NaN
    private var restAt = Double.NaN
    private var restX = 0.0
    private var restY = 0.0
    private var restTheta = 0.0

    val running get() = end == ChaseEnd.RUNNING
    fun elapsed(now: Double) = if (startedAt.isNaN()) 0.0 else now - startedAt

    fun start(now: Double) {
        pickups.reset()
        startedAt = now
        lastAimAt = now
        restAt = Double.NaN
        end = if (budgetS <= 0.0) ChaseEnd.OUT_OF_TIME else ChaseEnd.RUNNING
    }

    /**
     * [hasAim]: there is a ball to chase now. [balls] is the ball map, for the pickup count. [theta] is the
     * robot's heading and [commanded] the power the chase gave it in the last loop, for the blocked check:
     * a robot that is driven at a ball and has not moved for [ChaseLimits.stallS] is blocked.
     */
    fun step(
        now: Double, rx: Double, ry: Double, hasAim: Boolean, balls: List<MapBall>,
        theta: Double = 0.0, commanded: DrivePower = DrivePower.STOP,
    ): ChaseEnd {
        check(!startedAt.isNaN()) { "ChaseSession.step before start" }
        if (!running) return end
        pickups.update(rx, ry, balls)
        if (hasAim) lastAimAt = now
        val driving = hasAim && (hypot(commanded.forward, commanded.left) > limits.stallPower || abs(commanded.turn) > limits.stallPower)
        val moved = hypot(rx - restX, ry - restY) > limits.stallMove || abs((theta - restTheta).IEEErem(2 * Math.PI)) > limits.stallTurn
        if (!driving || moved || restAt.isNaN()) {
            restAt = now
            restX = rx
            restY = ry
            restTheta = theta
        }
        val blocked = limits.stallS > 0 && now - restAt >= limits.stallS
        end = when {
            now - startedAt >= budgetS -> ChaseEnd.OUT_OF_TIME
            !limits.robotArea.contains(rx, ry) -> ChaseEnd.LEFT_AREA
            limits.maxBalls > 0 && pickups.collected >= limits.maxBalls -> ChaseEnd.ENOUGH_BALLS
            blocked -> ChaseEnd.STALLED
            now - lastAimAt >= limits.noBallS -> ChaseEnd.NOTHING_TO_CHASE
            else -> ChaseEnd.RUNNING
        }
        return end
    }
}
