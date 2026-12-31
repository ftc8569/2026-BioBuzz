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
import kotlin.math.sqrt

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
    /**
     * GUESS: in/s^2 before the wheels slip. The wheels have this much grip to share: the sideways
     * acceleration (translation) and the turn's tangential acceleration at [turnRadius] add as vectors.
     */
    val gripAccel: Double = 330.0,
    val stictionPower: Double = 0.04,    // GUESS: power that does not move the robot
    val length: Double = 18.0,           // GUESS: the frame limit; BioBuzzBackupAuto has a TODO for it
    val width: Double = 18.0,            // GUESS
    val batteryOpenVolts: Double = 13.0,
    val batteryOhms: Double = 0.03,      // GUESS
    val shooterRpmPerVolt: Double = 1 / 0.00240, // The team's estimated kV. Not characterized.
    /** V before the flywheels turn at all. 3.55 on the rebuilt shooter (docs/control/data/flywheel-2026-12-30). */
    val shooterStaticVolts: Double = 0.0,
    val shooterTau: Double = 0.60,       // GUESS: the real flywheel's inertia is not measured
    val shotDropFraction: Double = 0.10, // GUESS: speed a ball takes from the wheels
    /** GUESS: in, the height the ball leaves the shooter at. */
    val launchHeight: Double = 14.0,
    /** GUESS: degrees above the floor. 65 is steep enough that the ball comes down into the mouth. */
    val launchAngleDeg: Double = 65.0,
    /** GUESS: in along the shot from the robot's center to where the ball leaves. */
    val exitOffset: Double = 0.0,
    /**
     * GUESS: where the shooter points, in degrees counterclockwise from the robot's front. 180 is out of
     * the REAR: every shooting auto starts with its front to its own wall and its back in line with its own
     * HIVE. The TeleOp's own aim setting (HiveAimTuning.shooterYawLeftDegrees) is 0, which contradicts this.
     */
    val shooterYawDeg: Double = 180.0,
    /** The turret's servos turn the shooter. Off for the OpModes that are simulated with a centered turret. */
    val turretTurns: Boolean = false,
    val turretDegreesPerSecond: Double = 412.0, // GUESS: MatchTeleOpTuning's 1000 ms for the full stroke
    /**
     * GUESS, calibrated: ball speed in in/s per flywheel RPM, so that the team's preset RPM from red's far
     * parking start goes through the middle of the mouth (see [SimField.calibratedSpeedPerRpm]). It assumes the
     * preset was tuned to score from there. Pass your own when you [copy] the angle or height.
     */
    val shotSpeedPerRpm: Double = SimField.calibratedSpeedPerRpm(launchHeight, launchAngleDeg, shooterYawDeg, exitOffset),
    /**
     * GUESS: weights that make a HIVE tip as the field setup guide says (8 POLLEN, or 3 NECTAR + 3 POLLEN,
     * but not 7 POLLEN and not 3 NECTAR + 2 POLLEN): 7.5 is the limit, a POLLEN weighs 1, so a NECTAR
     * weighs between 1.5 and 1.83. They are not the real masses.
     */
    val pollenWeight: Double = 1.0,
    val nectarWeight: Double = 1.6,
    val tipWeight: Double = 7.5,
    /** Section 10.3.4: ROBOTS start the MATCH contacting 4 pre-loaded POLLEN. */
    val preload: Int = 4,
    /** Rule G407: at most 4 under CONTROL at once. How many really fit is not known. */
    val hopperCapacity: Int = 4,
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
    /** GUESS: s from the moment a ball camera picture is taken until the OpMode can read it. */
    val cameraLatencySeconds: Double = SimBallCamera.LATENCY,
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
    /** Which way the motor is mounted: +1 when raw positive power does its forward job. */
    internal var mount = 1
    /** What the motor does for the robot: positive is its forward job. */
    val work get() = raw * mount
}

class SimEvent(val t: Double, val type: String, val text: String)

/** A shot that has come down: when, where and how it ended. [hive] is the HIVE whose mouth it met. */
class SimLanding(val t: Double, val shot: Int, val rpm: Double, val result: SimShotResult, val x: Double, val y: Double,
    val hive: SimAlliance?)

/**
 * The robot, the balls and the clock. Nothing here knows about OpModes. The robot's outline (a rotated
 * rectangle) runs into the walls, the HIVE frame and the FLOWERS (section 9, see [SimField]): it loses the
 * speed into them and keeps the speed along them. Shots fly in a drag-free arc and are counted when they
 * come down: in a raised CELL, which tips its HIVE when heavy enough, or short, long or wide. A ball that
 * falls out of a CELL, and one that misses, is gone: it does not come back onto the floor. Not modelled:
 * other robots, the HIVE's side frames and crossbar in the air, balls that bounce or roll, and a robot that
 * is slowed or stopped by rubbing a wall as it turns.
 */
class SimWorld(val params: SimParams, start: SimPose, balls: List<SimBall> = emptyList()) {
    companion object {
        const val FIELD = SimField.SIZE
        const val STEP = 0.0025
        private const val EPOCH = 100_000_000_000L // Away from 0, as System.nanoTime is on a robot.
        /** The encoder counts the hub returns are whole, over a 50 ms window. */
        const val TICKS_PER_REV = 28.0
        const val VELOCITY_WINDOW = 0.05
        const val BLOCKER_OPEN = 0.92
        const val BLOCKER_CLOSED = 0.0
        /** The outline is "in contact" with a wall closer than this, in. */
        const val WALL_CONTACT = 0.05
    }

    val motors = listOf("driveFL", "driveFR", "driveBL", "driveBR", "shooter1", "shooter2", "intake1", "intake2")
        .associateWith(::SimMotor)
    private val wheels = motors.values.take(4).toTypedArray()
    private val shooter1 = motors.getValue("shooter1")
    private val shooter2 = motors.getValue("shooter2")
    private val intake1 = motors.getValue("intake1")
    private val intake2 = motors.getValue("intake2")
    private val wheelStrength = params.wheelStrength.toDoubleArray()

    init {
        // Which way each motor is mounted: +1 when raw positive power does its forward job.
        mapOf("driveFL" to -1, "driveFR" to 1, "driveBL" to -1, "driveBR" to 1,
            "shooter1" to 1, "shooter2" to -1, "intake1" to -1, "intake2" to 1).forEach { (name, side) -> motors.getValue(name).mount = side }
    }

    private var steps = 0L
    var nanos = EPOCH
        private set
    val t get() = steps * STEP

    private var px = start.x
    private var py = start.y
    private var ph = start.h
    private var poseCache: SimPose? = start
    val pose: SimPose get() = poseCache ?: SimPose(px, py, ph).also { poseCache = it }
    /** Robot-frame velocity: forward, left (in/s), counterclockwise (rad/s). */
    var vx = 0.0; private set
    var vy = 0.0; private set
    var omega = 0.0; private set
    private var ox = 0.0
    private var oy = 0.0
    private var oh = 0.0
    private var odometryCache: SimPose? = SimPose(0.0, 0.0, 0.0)
    /** The pose the Pinpoint has integrated, in whatever frame the OpMode set it to. */
    val odometry: SimPose get() = odometryCache ?: SimPose(ox, oy, oh).also { odometryCache = it }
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
    /** Last positions written to the flower descorer's servos. */
    val flowerServos = mutableMapOf<String, Double>()
    /** Last position written to the hood. The simulated shot does not depend on it. */
    var hoodCommand: Double? = null
    /** Servo command of the turret pair, null without PWM. Center 0.5; a larger one turns clockwise (docs/hive-vision.md). */
    var turretCommand: Double? = null
    /** Degrees counterclockwise from the robot's front. */
    var turretDegrees = 0.0; private set
    /** 0 closed to 1 open. The servo stays where it is until it is commanded. */
    var blocker = 0.0; private set
    private var feeding = 0.0
    private var touchingWall = false
    /** The hardest contact with a wall, in/s into it. Resting against or brushing a wall is a small number. */
    var hardestWallHit = 0.0; private set
    /** The same for the HIVE frame and the FLOWERS. */
    var hardestObstacleHit = 0.0; private set
    /** How many times the robot touched the HIVE frame or a FLOWER: each contact counts once, until it is clear again. */
    var obstacleContacts = 0; private set

    /** The wall gaps the start pose already had, in: only that much overlap is forgiven, all run long. */
    private val startOverlap = DoubleArray(4)

    private val obstacles = SimField.obstacles.toTypedArray()
    private val touching = BooleanArray(obstacles.size)
    /** An obstacle the robot starts overlapping is ignored until the robot has been clear of it once. */
    private val ignored = BooleanArray(obstacles.size)
    private val reach = hypot(params.length, params.width) / 2
    private var satNx = 0.0
    private var satNy = 0.0
    private var wx = 0.0
    private var wy = 0.0

    /** The HIVEs: each starts with 3 NECTAR in its raised CELL, red's on the audience side, blue's on the far side. */
    val redHive = SimHive(SimAlliance.RED, params)
    val blueHive = SimHive(SimAlliance.BLUE, params)
    fun hive(alliance: SimAlliance) = if (alliance == SimAlliance.RED) redHive else blueHive
    private val shotsInBy = IntArray(2)
    private val tipsBy = IntArray(2)
    /** Shots that went in a raised CELL, and HIVEs that tipped. */
    val shotsIn get() = shotsInBy[0] + shotsInBy[1]
    val tips get() = tipsBy[0] + tipsBy[1]
    /** By HIVE (the alliance whose HIVE it is). */
    fun shotsIn(alliance: SimAlliance) = shotsInBy[alliance.ordinal]
    fun tips(alliance: SimAlliance) = tipsBy[alliance.ordinal]
    /** Every shot that has come down, in order of arrival. */
    val landings = mutableListOf<SimLanding>()

    private class Flying(val arrives: Double, val number: Int, val rpm: Double, val x: Double, val y: Double, val z: Double,
        val vx: Double, val vy: Double, val vz: Double)
    private val flying = ArrayList<Flying>(4)

    init {
        val c = cos(start.h); val s = sin(start.h)
        val ex = (params.length * abs(c) + params.width * abs(s)) / 2
        val ey = (params.length * abs(s) + params.width * abs(c)) / 2
        startOverlap[0] = max(0.0, ex - start.x)
        startOverlap[1] = max(0.0, ey - start.y)
        startOverlap[2] = max(0.0, ex - (FIELD - start.x))
        startOverlap[3] = max(0.0, ey - (FIELD - start.y))
        val over = startOverlap.max()
        if (over > 0.05) event("warning", "The start pose puts the %.0f x %.0f in robot %.1f in into the wall"
            .format(params.length, params.width, over))
        for (i in obstacles.indices) if (sat(start.x, start.y, c, s, obstacles[i]) > 0) {
            ignored[i] = true
            event("warning", "The start pose puts the robot inside the %s".format(obstacles[i].name))
        }
    }

    fun event(type: String, text: String) { events += SimEvent(t, type, text) }

    fun work(name: String) = motors.getValue(name).work

    /** For tests: drives the wheels as the OpMode would, each −1 to 1. [forward], [left], [turn] (counterclockwise). */
    fun drive(forward: Double, left: Double, turn: Double) {
        val p = doubleArrayOf(forward - left - turn, forward + left + turn, forward + left - turn, forward - left + turn)
        for (i in 0..3) wheels[i].power = (p[i] * wheels[i].mount * (if (wheels[i].reversed) -1 else 1)).coerceIn(-1.0, 1.0)
    }

    fun setOdometry(p: SimPose) {
        ox = p.x; oy = p.y; oh = p.h
        odometryCache = p
        odometryToField = pose * p.inverse()
    }

    val believed get() = odometryToField * odometry

    val shooterTicksPerSecond: Double
        get() = if (tickHistory.isEmpty()) 0.0 else
            floor(shooterTicks - tickHistory.first()) / VELOCITY_WINDOW
    val shooterPosition get() = shooterTicks.toInt()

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
        if (params.turretTurns) stepTurret()
        stepIntake()
        pushBalls()
        if (flying.isNotEmpty()) land()
    }

    private fun stepBattery() {
        // Stall current 9.2 A per motor, falling with speed.
        val wheelSpeed = hypot(vx / params.maxForward, vy / params.maxStrafe)
        var drive = 0.0
        for (w in wheels) drive += max(0.0, abs(w.power) - wheelSpeed)
        val shooter = 2 * max(0.0, abs(shooter1.work) - rpm / (12 * params.shooterRpmPerVolt))
        val intake = 0.4 * (abs(intake1.work) + abs(intake2.work))
        volts = params.batteryOpenVolts - params.batteryOhms * 9.2 * (drive + shooter + intake)
    }

    private fun wheelPower(i: Int): Double {
        val u = wheels[i].work * wheelStrength[i]
        val st = params.stictionPower
        return sign(u) * max(0.0, abs(u) - st) / (1 - st)
    }

    private fun stepDrive() {
        val p0 = wheelPower(0); val p1 = wheelPower(1); val p2 = wheelPower(2); val p3 = wheelPower(3)
        val gain = volts / 12.0
        var coasting = true
        for (w in wheels) if (w.power != 0.0 || w.zeroPower != ZeroPowerBehavior.FLOAT) coasting = false
        if (coasting) {
            vx = sign(vx) * max(0.0, abs(vx) - params.coastForward * STEP)
            vy = sign(vy) * max(0.0, abs(vy) - params.coastStrafe * STEP)
            omega = sign(omega) * max(0.0, abs(omega) - params.coastForward / params.turnRadius * STEP)
        } else {
            val forward = (p0 + p1 + p2 + p3) / 4 * params.maxForward * gain
            val strafe = (-p0 + p1 + p2 - p3) / 4 * params.maxStrafe * gain
            val turn = (-p0 + p1 - p2 + p3) / 4 * params.maxForward / params.turnRadius * gain
            var ax = (forward - vx) / params.driveTau
            var ay = (strafe - vy) / params.driveTau
            var aw = (turn - omega) / params.turnTau
            // One budget of grip for pushing and turning, whatever the sign: speeding up, braking and reversing
            // all ask for (wanted - actual) / tau. The turn costs its tangential acceleration at turnRadius.
            val tangential = aw * params.turnRadius
            val demand = sqrt(ax * ax + ay * ay + tangential * tangential)
            if (demand > params.gripAccel) {
                val k = params.gripAccel / demand
                ax *= k; ay *= k; aw *= k
            }
            vx += ax * STEP
            vy += ay * STEP
            omega += aw * STEP
        }
        val x0 = px; val y0 = py; val h0 = ph
        val c0 = cos(h0); val s0 = sin(h0)
        wx = x0 + c0 * vx * STEP - s0 * vy * STEP
        wy = y0 + s0 * vx * STEP + c0 * vy * STEP
        val h = h0 + omega * STEP
        val c = cos(h); val s = sin(h)
        resolveObstacles(c, s)
        val ex = (params.length * abs(c) + params.width * abs(s)) / 2
        val ey = (params.length * abs(s) + params.width * abs(c)) / 2
        val left0 = ex - startOverlap[0]; val bottom0 = ey - startOverlap[1]
        val right0 = ex - startOverlap[2]; val top0 = ey - startOverlap[3]
        var x = wx.coerceIn(left0, FIELD - right0)
        var y = wy.coerceIn(bottom0, FIELD - top0)
        if (x != wx || y != wy) {
            var fx = c * vx - s * vy
            var fy = s * vx + c * vy
            val into = max(if (x != wx) abs(fx) else 0.0, if (y != wy) abs(fy) else 0.0)
            hardestWallHit = max(hardestWallHit, into)
            if (!touchingWall) event("warning", "Touched the wall at %.1f, %.1f (%.0f in/s)".format(x, y, into))
            touchingWall = true
            // Lose the speed into the wall, keep the speed along it.
            if (x != wx) fx = 0.0
            if (y != wy) fy = 0.0
            vx = c * fx + s * fy
            vy = -s * fx + c * fy
            // The wall may have pushed the robot into a FLOWER or the frame: the obstacle wins.
            wx = x; wy = y
            resolveObstacles(c, s)
            x = wx; y = wy
        }
        // One contact lasts until the robot is clearly away from the wall again.
        if (touchingWall && px > left0 + 0.5 && py > bottom0 + 0.5 && FIELD - px > right0 + 0.5 && FIELD - py > top0 + 0.5) touchingWall = false
        px = x; py = y; ph = h
        poseCache = null
        // Dead wheels measure what the robot really did, wall or not.
        val dx = x - x0; val dy = y - y0
        val lx = (c0 * dx + s0 * dy) * (1 + params.odometryScale)
        val ly = (-s0 * dx + c0 * dy) * (1 + params.odometryScale)
        val lh = (h - h0) * (1 + params.odometryTurnScale)
        ox += cos(oh) * lx - sin(oh) * ly
        oy += sin(oh) * lx + cos(oh) * ly
        oh += lh
        odometryCache = null
    }

    /**
     * Separating-axis test of the robot's outline at ([x], [y]) turned by ([c], [s]) against [b]: the
     * overlap in inches along the axis it is least (positive), or minus the gap along the axis it is most
     * apart. [satNx], [satNy] is that axis, pointing from the box to the robot.
     */
    private fun sat(x: Double, y: Double, c: Double, s: Double, b: SimBox): Double {
        val hl = params.length / 2; val hw = params.width / 2
        val ac = abs(c); val asn = abs(s)
        val dx = x - b.cx; val dy = y - b.cy
        var best = hl * ac + hw * asn + b.ex - abs(dx)
        satNx = if (dx < 0) -1.0 else 1.0; satNy = 0.0
        val overY = hl * asn + hw * ac + b.ey - abs(dy)
        if (overY < best) { best = overY; satNx = 0.0; satNy = if (dy < 0) -1.0 else 1.0 }
        val along = dx * c + dy * s
        val overAlong = hl + b.ex * ac + b.ey * asn - abs(along)
        if (overAlong < best) { best = overAlong; val side = if (along < 0) -1.0 else 1.0; satNx = c * side; satNy = s * side }
        val across = -dx * s + dy * c
        val overAcross = hw + b.ex * asn + b.ey * ac - abs(across)
        if (overAcross < best) { best = overAcross; val side = if (across < 0) -1.0 else 1.0; satNx = -s * side; satNy = c * side }
        return best
    }

    /** Pushes the working position ([wx], [wy]) out of every obstacle it overlaps and takes the speed into it. */
    private fun resolveObstacles(c: Double, s: Double) {
        for (i in obstacles.indices) {
            val b = obstacles[i]
            if (abs(wx - b.cx) > reach + b.ex || abs(wy - b.cy) > reach + b.ey) { touching[i] = false; ignored[i] = false; continue }
            val depth = sat(wx, wy, c, s, b)
            if (depth <= 0) {
                if (depth < -0.5) touching[i] = false
                if (depth < 0) ignored[i] = false
                continue
            }
            if (ignored[i]) continue
            wx += satNx * depth
            wy += satNy * depth
            val fx = c * vx - s * vy
            val fy = s * vx + c * vy
            val toward = fx * satNx + fy * satNy
            var into = 0.0
            if (toward < 0) {
                into = -toward
                val gx = fx - toward * satNx
                val gy = fy - toward * satNy
                vx = c * gx + s * gy
                vy = -s * gx + c * gy
            }
            hardestObstacleHit = max(hardestObstacleHit, into)
            if (!touching[i]) {
                touching[i] = true
                obstacleContacts++
                event("warning", "Touched the %s at %.1f, %.1f (%.0f in/s)".format(b.name, wx, wy, into))
            }
        }
    }

    /** How far the robot's outline overlaps [box] (positive, in), or minus the gap between them along their best separating axis. */
    fun overlap(box: SimBox) = sat(px, py, cos(ph), sin(ph), box)

    /** True when any part of the outline is inside [alliance]'s LOADING ZONE (section 10.5: "at least partially"). */
    fun inLoadingZone(alliance: SimAlliance) = overlap(SimField.zone(alliance)) > 0

    /** Parked: at least partially in the alliance's LOADING ZONE and not touching the wall any more. */
    fun parked(alliance: SimAlliance) = inLoadingZone(alliance) && left

    /** How far the outline is from the nearest wall, in. Negative when it reaches into one. */
    val wallGap: Double get() {
        val ex = (params.length * abs(cos(ph)) + params.width * abs(sin(ph))) / 2
        val ey = (params.length * abs(sin(ph)) + params.width * abs(cos(ph))) / 2
        return min(min(px - ex, py - ey), min(FIELD - px - ex, FIELD - py - ey))
    }

    /** No longer contacting the wall (closer than [WALL_CONTACT] counts as contact). */
    val left get() = wallGap > WALL_CONTACT

    private fun stepShooter() {
        val u = (shooter1.work + shooter2.work) / 2
        val free = max(0.0, abs(u) * volts - params.shooterStaticVolts) * sign(u) * params.shooterRpmPerVolt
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

    private fun stepTurret() {
        val target = (0.5 - (turretCommand ?: return)) * 412.07
        turretDegrees += (target - turretDegrees).coerceIn(-STEP * params.turretDegreesPerSecond, STEP * params.turretDegreesPerSecond)
    }

    private fun stepIntake() {
        val power = min(intake1.work, intake2.work)
        if (power <= 0.05) { feeding = 0.0; return }
        if (blocker > 0.9 && hopper > 0) {
            feeding += power * STEP / params.feedSecondsPerBall
            if (feeding >= 1) {
                feeding = 0.0
                hopper--
                shots++
                shotRpms += rpm
                event("shot", "Ball %d left at %.0f RPM".format(shots, rpm))
                launch(rpm)
                rpm *= 1 - params.shotDropFraction
            }
        }
        if (balls.isEmpty() || hopper >= params.hopperCapacity) return
        // The intake mouth reaches 3 in ahead of the frame and is 2 in narrower on each side.
        val c = cos(ph); val s = sin(ph)
        val taken = balls.firstOrNull {
            val dx = it.x - px; val dy = it.y - py
            val bx = c * dx + s * dy; val by = -s * dx + c * dy
            bx in params.length / 2 - 2..params.length / 2 + 3 && abs(by) < params.width / 2 - 2
        } ?: return
        balls.remove(taken)
        hopper++
        pickups++
        event("pickup", "Picked up ball %d (%s)".format(taken.id, taken.color))
    }

    /**
     * A ball leaves the shooter at the flywheel's speed, [SimParams.shooterYawDeg] from the robot's front, with the
     * robot's own velocity added. It is counted when it comes down, a flight later.
     */
    internal fun launch(rpm: Double) {
        val speed = params.shotSpeedPerRpm * rpm
        val up = Math.toRadians(params.launchAngleDeg)
        val aim = ph + Math.toRadians(params.shooterYawDeg + turretDegrees)
        val horizontal = speed * cos(up)
        val c = cos(ph); val s = sin(ph)
        val fx = horizontal * cos(aim) + c * vx - s * vy
        val fy = horizontal * sin(aim) + s * vx + c * vy
        val x0 = px + params.exitOffset * cos(aim)
        val y0 = py + params.exitOffset * sin(aim)
        val flight = SimField.flight(x0, y0, params.launchHeight, fx, fy, speed * sin(up), redHive.side, blueHive.side)
        flying += Flying(t + flight.seconds, shots, rpm, x0, y0, params.launchHeight, fx, fy, speed * sin(up))
    }

    /** Settles the shots that come down now, against the CELLs as they stand. */
    private fun land() {
        var i = 0
        while (i < flying.size) {
            val f = flying[i]
            if (f.arrives > t + 1e-9) { i++; continue }
            flying.removeAt(i)
            val flight = SimField.flight(f.x, f.y, f.z, f.vx, f.vy, f.vz, redHive.side, blueHive.side)
            landings += SimLanding(t, f.number, f.rpm, flight.result, flight.x, flight.y, flight.hive)
            if (flight.result != SimShotResult.IN) {
                event("miss", "Shot %d %s, %s (%.0f RPM)".format(f.number, flight.result.text, flight.note, f.rpm))
                continue
            }
            val alliance = checkNotNull(flight.hive)
            val hive = hive(alliance)
            shotsInBy[alliance.ordinal]++
            event("score", "Shot %d in the %s HIVE (%.0f RPM)".format(f.number, alliance.text, f.rpm))
            val pollen = hive.pollen + 1
            val nectar = hive.nectar
            if (hive.add()) {
                tipsBy[alliance.ordinal]++
                event("tip", "The %s HIVE tipped with %d POLLEN and %d NECTAR; its other side is up, empty".format(alliance.text, pollen, nectar))
            }
        }
    }

    /** A ball under the frame is moved out along the shortest way, and kept out of the HIVE frame and the FLOWERS. It does not roll on. */
    private fun pushBalls() {
        if (balls.isEmpty()) return
        val c = cos(ph); val s = sin(ph)
        val near = reach + 2
        for (ball in balls) {
            val dx = ball.x - px; val dy = ball.y - py
            if (abs(dx) > near || abs(dy) > near) continue
            val bx = c * dx + s * dy; val by = -s * dx + c * dy
            val overX = params.length / 2 + ball.radius - abs(bx)
            val overY = params.width / 2 + ball.radius - abs(by)
            if (overX <= 0 || overY <= 0) continue
            val lx: Double; val ly: Double
            if (overX < overY) { lx = bx + overX * side(bx); ly = by } else { lx = bx; ly = by + overY * side(by) }
            ball.x = (px + c * lx - s * ly).coerceIn(ball.radius, FIELD - ball.radius)
            ball.y = (py + s * lx + c * ly).coerceIn(ball.radius, FIELD - ball.radius)
            keepOut(ball)
        }
    }

    private fun keepOut(ball: SimBall) {
        for (b in obstacles) {
            val qx = ball.x.coerceIn(b.x0, b.x1)
            val qy = ball.y.coerceIn(b.y0, b.y1)
            val d = hypot(ball.x - qx, ball.y - qy)
            if (d >= ball.radius) continue
            if (d > 1e-9) {
                ball.x = qx + (ball.x - qx) / d * ball.radius
                ball.y = qy + (ball.y - qy) / d * ball.radius
            } else {
                // The center is inside the box: out through the nearest face.
                val left = ball.x - b.x0; val right = b.x1 - ball.x; val low = ball.y - b.y0; val high = b.y1 - ball.y
                val least = min(min(left, right), min(low, high))
                when (least) {
                    left -> ball.x = b.x0 - ball.radius
                    right -> ball.x = b.x1 + ball.radius
                    low -> ball.y = b.y0 - ball.radius
                    else -> ball.y = b.y1 + ball.radius
                }
            }
            ball.x = ball.x.coerceIn(ball.radius, FIELD - ball.radius)
            ball.y = ball.y.coerceIn(ball.radius, FIELD - ball.radius)
        }
    }

    private fun side(v: Double) = if (v < 0) -1.0 else 1.0

    fun headingErrorTo(h: Double) = Math.toDegrees(abs(wrapRadians(pose.h - h)))
    val stopped get() = hypot(vx, vy) < 0.5 && abs(omega) < PI / 180
}
