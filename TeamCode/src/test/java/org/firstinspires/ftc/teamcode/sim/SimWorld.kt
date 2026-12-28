package org.firstinspires.ftc.teamcode.sim

import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import org.firstinspires.ftc.teamcode.pedro.Constants
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sign
import kotlin.math.sin

/** Pedro's field frame: inches from a field corner, heading in radians counterclockwise from +x. */
data class SimPose(val x: Double, val y: Double, val h: Double) {
    /** [local] is a pose relative to this one. */
    operator fun times(local: SimPose) = SimPose(
        x + cos(h) * local.x - sin(h) * local.y, y + sin(h) * local.x + cos(h) * local.y, h + local.h)
    fun inverse() = SimPose(-cos(h) * x - sin(h) * y, sin(h) * x - cos(h) * y, -h)
}

fun wrapRadians(a: Double) = atan2(sin(a), cos(a))

class SimBall(val id: Int, val color: Char, var x: Double, var y: Double) {
    val radius get() = if (color == 'Y') 1.4 else 1.8
}

/**
 * What the simulator assumes about the robot. The drivetrain speeds and coasting come from the
 * values the team tuned on the robot (pedro/Constants). Everything marked GUESS was not measured:
 * change it here, and treat a result that depends on it as a question for the real robot.
 */
data class SimParams(
    val maxForward: Double = Constants.foresightConfig.maxAchievableForwardVelocity.get(),
    val maxStrafe: Double = Constants.foresightConfig.maxAchievableStrafeVelocity.get(),
    val coastForward: Double = Constants.foresightConfig.naturalForwardDeceleration.get(),
    val coastStrafe: Double = Constants.foresightConfig.naturalStrafeDeceleration.get(),
    val driveTau: Double = 0.22,         // GUESS: s to reach 63% of the commanded speed
    val turnTau: Double = 0.18,          // GUESS
    val turnRadius: Double = 14.0,       // GUESS: in, half track + half wheelbase
    val gripAccel: Double = 330.0,       // GUESS: in/s^2 before the wheels slip
    val stictionPower: Double = 0.04,    // GUESS: power that does not move the robot
    val length: Double = 18.0,           // GUESS: the frame limit; BioBuzzBackupAuto has a TODO for it
    val width: Double = 18.0,            // GUESS
    val batteryOpenVolts: Double = 13.0,
    val batteryOhms: Double = 0.03,      // GUESS
    val shooterRpmPerVolt: Double = 1 / 0.00240, // The team's estimated kV. Not characterized.
    val shooterTau: Double = 0.60,       // GUESS: the real flywheel's inertia is not measured
    val shotDropFraction: Double = 0.10, // GUESS: speed a ball takes from the wheels
    val preload: Int = 3,                // GUESS
    val hopperCapacity: Int = 5,         // GUESS
    val feedSecondsPerBall: Double = 0.35, // GUESS: at full intake power
    val servoSeconds: Double = 0.15,     // GUESS: blocker travel
    val loopSeconds: Double = 0.015,     // GUESS: one pass of the control loop, Pinpoint read included
    val loopJitter: Double = 0.0,        // Each pass takes up to this share longer
    val loopStallSeconds: Double = 0.0,  // One slow pass (camera, garbage collection, hub) ...
    val loopStallEvery: Double = 1.0,    // ... this often, in s
    /** Chooses the random numbers of a run. The same seed gives the same run. */
    val seed: Long = 1,
    /** Odometry errors, as a share of the distance driven and in radians per radian turned. */
    val odometryScale: Double = 0.0,
    val odometryTurnScale: Double = 0.0,
    /** Drive strength of each wheel relative to the others: FL, FR, BL, BR. */
    val wheelStrength: List<Double> = listOf(1.0, 1.0, 1.0, 1.0),
)

/** A motor as the OpMode sees it. [raw] is what reaches the motor after the configured direction. */
class SimMotor(val name: String) {
    var power = 0.0
        set(value) {
            require(value in -1.0..1.0) { "$name was given power $value" }
            field = value
            writes++
        }
    var reversed = false
    var zeroPower = ZeroPowerBehavior.BRAKE
    var writes = 0L
    val raw get() = if (reversed) -power else power
}

class SimEvent(val t: Double, val type: String, val text: String)

/**
 * The robot, the balls and the clock. Nothing here knows about OpModes. Not modelled: other
 * robots, the HIVE and the FLOWERS as obstacles, where a shot lands, and balls that bounce.
 */
class SimWorld(val params: SimParams, start: SimPose, balls: List<SimBall> = emptyList()) {
    companion object {
        const val FIELD = 141.5
        const val STEP = 0.0025
        private const val EPOCH = 100_000_000_000L // Away from 0, as System.nanoTime is on a robot.
        /** The encoder counts the hub returns are whole, over a 50 ms window. */
        const val TICKS_PER_REV = 28.0
        const val VELOCITY_WINDOW = 0.05
        const val BLOCKER_OPEN = 0.65
        const val BLOCKER_CLOSED = 0.78
    }

    val motors = listOf("driveFL", "driveFR", "driveBL", "driveBR", "shooter1", "shooter2", "intake1", "intake2")
        .associateWith(::SimMotor)
    private val wheels = motors.values.take(4)
    /** Which way each motor is mounted: +1 when raw positive power does its forward job. */
    private val mounting = mapOf("driveFL" to -1, "driveFR" to 1, "driveBL" to -1, "driveBR" to 1,
        "shooter1" to 1, "shooter2" to -1, "intake1" to -1, "intake2" to 1)

    private var steps = 0L
    var nanos = EPOCH
        private set
    val t get() = steps * STEP

    var pose = start
        private set
    /** Robot-frame velocity: forward, left (in/s), counterclockwise (rad/s). */
    var vx = 0.0; private set
    var vy = 0.0; private set
    var omega = 0.0; private set
    /** The pose the Pinpoint has integrated, in whatever frame the OpMode set it to. */
    var odometry = SimPose(0.0, 0.0, 0.0)
        private set
    /** Turns an odometry pose into the field frame, for the trace. Fixed when the OpMode sets a pose. */
    var odometryToField = start
        private set

    val balls = balls.toMutableList()
    var hopper = params.preload
        private set
    var shots = 0; private set
    var pickups = 0; private set
    val shotRpms = mutableListOf<Double>()
    val events = mutableListOf<SimEvent>()
    var volts = params.batteryOpenVolts
        private set
    var rpm = 0.0; private set
    private var shooterTicks = 0.0
    private val tickHistory = ArrayDeque<Double>()
    var blockerCommand: Double? = null
    /** 0 closed to 1 open. The servo stays where it is until it is commanded. */
    var blocker = 0.0; private set
    private var feeding = 0.0
    private var touchingWall = false
    /** The hardest contact with a wall, in/s into it. Resting against or brushing a wall is a small number. */
    var hardestWallHit = 0.0; private set
    private fun needs(p: SimPose) = extents(p).let { (x, y) -> listOf(x, y, x, y) }
    private fun room(p: SimPose) = listOf(p.x, p.y, FIELD - p.x, FIELD - p.y)
    /** How far the outline reaches past each wall at the start pose. Only that much is forgiven, all run long. */
    private val startOverlap = room(start).zip(needs(start)) { have, need -> max(0.0, need - have) }

    init {
        val over = startOverlap.max()
        if (over > 0.05) event("warning", "The start pose puts the %.0f x %.0f in robot %.1f in into the wall"
            .format(params.length, params.width, over))
    }

    fun event(type: String, text: String) { events += SimEvent(t, type, text) }

    fun work(name: String) = motors.getValue(name).raw * mounting.getValue(name)

    fun setOdometry(p: SimPose) {
        odometry = p
        odometryToField = pose * p.inverse()
    }

    val believed get() = odometryToField * odometry

    val shooterTicksPerSecond: Double
        get() = if (tickHistory.isEmpty()) 0.0 else
            floor(shooterTicks - tickHistory.first()) / VELOCITY_WINDOW
    val shooterPosition get() = shooterTicks.toInt()

    /** Half the field-frame bounding box of the robot. */
    private fun extents(p: SimPose): Pair<Double, Double> {
        val c = abs(cos(p.h)); val s = abs(sin(p.h))
        return Pair((params.length * c + params.width * s) / 2, (params.length * s + params.width * c) / 2)
    }

    private val random = java.util.Random(params.seed)
    private var stallAt = params.loopStallEvery

    /** How long this pass of the control loop takes. */
    fun loopTime(): Double {
        val stalled = params.loopStallSeconds > 0 && t >= stallAt
        if (stalled) stallAt = t + params.loopStallEvery
        val jitter = if (params.loopJitter > 0) random.nextDouble() * params.loopJitter else 0.0
        return if (stalled) params.loopStallSeconds else params.loopSeconds * (1 + jitter)
    }

    fun advance(seconds: Double) = repeat(Math.round(seconds / STEP).toInt()) { step() }

    private fun step() {
        steps++
        nanos = EPOCH + Math.round(steps * STEP * 1e9)
        stepBattery()
        stepDrive()
        stepShooter()
        stepIntake()
        pushBalls()
    }

    private fun stepBattery() {
        // Stall current 9.2 A per motor, falling with speed.
        val wheelSpeed = hypot(vx / params.maxForward, vy / params.maxStrafe)
        val drive = wheels.sumOf { max(0.0, abs(it.power) - wheelSpeed) }
        val shooter = 2 * max(0.0, abs(work("shooter1")) - rpm / (12 * params.shooterRpmPerVolt))
        val intake = 0.4 * (abs(work("intake1")) + abs(work("intake2")))
        volts = params.batteryOpenVolts - params.batteryOhms * 9.2 * (drive + shooter + intake)
    }

    private fun stepDrive() {
        val p = wheels.mapIndexed { i, m ->
            val u = work(m.name) * params.wheelStrength[i]
            sign(u) * max(0.0, abs(u) - params.stictionPower) / (1 - params.stictionPower)
        }
        val gain = volts / 12.0
        val coasting = wheels.all { it.power == 0.0 && it.zeroPower == ZeroPowerBehavior.FLOAT }
        if (coasting) {
            vx = sign(vx) * max(0.0, abs(vx) - params.coastForward * STEP)
            vy = sign(vy) * max(0.0, abs(vy) - params.coastStrafe * STEP)
            omega = sign(omega) * max(0.0, abs(omega) - params.coastForward / params.turnRadius * STEP)
        } else {
            val forward = (p[0] + p[1] + p[2] + p[3]) / 4 * params.maxForward * gain
            val left = (-p[0] + p[1] + p[2] - p[3]) / 4 * params.maxStrafe * gain
            val turn = (-p[0] + p[1] - p[2] + p[3]) / 4 * params.maxForward / params.turnRadius * gain
            var ax = (forward - vx) / params.driveTau
            var ay = (left - vy) / params.driveTau
            val a = hypot(ax, ay)
            if (a > params.gripAccel) { ax *= params.gripAccel / a; ay *= params.gripAccel / a }
            vx += ax * STEP
            vy += ay * STEP
            omega += (turn - omega) / params.turnTau * STEP
        }
        val before = pose
        val moved = pose * SimPose(vx * STEP, vy * STEP, omega * STEP)
        val (left0, bottom0, right0, top0) = needs(moved).zip(startOverlap) { need, over -> need - over }
        val x = moved.x.coerceIn(left0, FIELD - right0)
        val y = moved.y.coerceIn(bottom0, FIELD - top0)
        val hit = x != moved.x || y != moved.y
        if (hit) {
            val into = max(if (x != moved.x) abs(cos(moved.h) * vx - sin(moved.h) * vy) else 0.0,
                if (y != moved.y) abs(sin(moved.h) * vx + cos(moved.h) * vy) else 0.0)
            hardestWallHit = max(hardestWallHit, into)
            if (!touchingWall) event("warning", "Touched the wall at %.1f, %.1f (%.0f in/s)".format(x, y, into))
            touchingWall = true
            // Lose the speed into the wall, keep the speed along it.
            var fx = cos(moved.h) * vx - sin(moved.h) * vy
            var fy = sin(moved.h) * vx + cos(moved.h) * vy
            if (x != moved.x) fx = 0.0
            if (y != moved.y) fy = 0.0
            vx = cos(moved.h) * fx + sin(moved.h) * fy
            vy = -sin(moved.h) * fx + cos(moved.h) * fy
        }
        // One contact lasts until the robot is clearly away from the wall again.
        if (touchingWall && room(pose).zip(listOf(left0, bottom0, right0, top0)).all { (have, need) -> have > need + 0.5 }) touchingWall = false
        pose = SimPose(x, y, moved.h)
        // Dead wheels measure what the robot really did, wall or not.
        val d = before.inverse() * pose
        odometry = odometry * SimPose(d.x * (1 + params.odometryScale), d.y * (1 + params.odometryScale),
            d.h * (1 + params.odometryTurnScale))
    }

    private fun stepShooter() {
        val u = (work("shooter1") + work("shooter2")) / 2
        val free = u * volts * params.shooterRpmPerVolt
        // Both flywheels float at zero power, so they coast down about four times slower.
        rpm += (free - rpm) / (if (u == 0.0) 4 * params.shooterTau else params.shooterTau) * STEP
        shooterTicks += rpm / 60 * TICKS_PER_REV * STEP
        tickHistory.addLast(shooterTicks)
        while (tickHistory.size > (VELOCITY_WINDOW / STEP).toInt() + 1) tickHistory.removeFirst()
        blockerCommand?.let {
            val target = ((BLOCKER_CLOSED - it) / (BLOCKER_CLOSED - BLOCKER_OPEN)).coerceIn(0.0, 1.0)
            blocker += (target - blocker).coerceIn(-STEP / params.servoSeconds, STEP / params.servoSeconds)
        }
    }

    private fun stepIntake() {
        val power = min(work("intake1"), work("intake2"))
        if (power <= 0.05) { feeding = 0.0; return }
        if (blocker > 0.9 && hopper > 0) {
            feeding += power * STEP / params.feedSecondsPerBall
            if (feeding >= 1) {
                feeding = 0.0
                hopper--
                shots++
                shotRpms += rpm
                event("shot", "Ball %d left at %.0f RPM".format(shots, rpm))
                rpm *= 1 - params.shotDropFraction
            }
        }
        // The intake mouth reaches 3 in ahead of the frame and is 2 in narrower on each side.
        val taken = balls.firstOrNull {
            val b = pose.inverse() * SimPose(it.x, it.y, 0.0)
            hopper < params.hopperCapacity && b.x in params.length / 2 - 2..params.length / 2 + 3 &&
                abs(b.y) < params.width / 2 - 2
        } ?: return
        balls.remove(taken)
        hopper++
        pickups++
        event("pickup", "Picked up ball %d (%s)".format(taken.id, taken.color))
    }

    /** A ball under the frame is moved out along the shortest way. It does not roll on. */
    private fun pushBalls() {
        val inverse = pose.inverse()
        for (ball in balls) {
            val b = inverse * SimPose(ball.x, ball.y, 0.0)
            val overX = params.length / 2 + ball.radius - abs(b.x)
            val overY = params.width / 2 + ball.radius - abs(b.y)
            if (overX <= 0 || overY <= 0) continue
            val out = if (overX < overY) SimPose(b.x + overX * side(b.x), b.y, 0.0)
                else SimPose(b.x, b.y + overY * side(b.y), 0.0)
            val p = pose * out
            ball.x = p.x.coerceIn(ball.radius, FIELD - ball.radius)
            ball.y = p.y.coerceIn(ball.radius, FIELD - ball.radius)
        }
    }

    private fun side(v: Double) = if (v < 0) -1.0 else 1.0

    fun headingErrorTo(h: Double) = Math.toDegrees(abs(wrapRadians(pose.h - h)))
    val stopped get() = hypot(vx, vy) < 0.5 && abs(omega) < PI / 180
}
