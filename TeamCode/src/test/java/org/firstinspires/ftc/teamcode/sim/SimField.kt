package org.firstinspires.ftc.teamcode.sim

import org.firstinspires.ftc.teamcode.autodog.FlowerZones
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

enum class SimAlliance(val text: String) {
    RED("red"), BLUE("blue");
    val other get() = if (this == RED) BLUE else RED
}

/** A box on the floor, in field inches. */
class SimBox(val name: String, val x0: Double, val y0: Double, val x1: Double, val y1: Double) {
    val cx = (x0 + x1) / 2
    val cy = (y0 + y1) / 2
    val ex = (x1 - x0) / 2
    val ey = (y1 - y0) / 2
}

/** How a shot ended. */
enum class SimShotResult(val text: String) { IN("in"), SHORT("short"), LONG("long"), WIDE("wide") }

/**
 * Where a shot ends: [x], [y] on the field, after [seconds] in the air. [hive] is the HIVE whose
 * mouth the ball met (in it, or on its lip); null when the ball came down on the floor or left the field.
 */
class SimFlight(val result: SimShotResult, val x: Double, val y: Double, val seconds: Double, val hive: SimAlliance?,
    val note: String)

/**
 * The field the simulator plays on, as the "2026-2027 FIRST Tech Challenge Competition Manual, BIOBUZZ,
 * version TU15" draws it (https://ftc-resources.firstinspires.org/ftc/game/manual). Pedro's frame:
 * inches, origin in the audience-left corner, +x toward blue, +y away from the audience, red on the left.
 * The FIELD is 141.5 in square, the team's inside size (the manual says "approximately 144"), so
 * everything the manual measures from the middle is measured from [CENTER]. Whatever the manual does
 * not give is marked GUESS here and kept to the least that makes the geometry work.
 */
object SimField {
    const val SIZE = 141.5
    const val CENTER = SIZE / 2
    private const val INCH = 0.0254
    /** Gravity, in/s^2. */
    const val GRAVITY = 386.09

    // ---- The HIVE (section 9.6.1, figure 9-8)

    /** Half the 49.46 in width of the HIVE's base (x): the outer faces of the two side frames. */
    const val FRAME_HALF_X = 24.73
    /** Half the 38.95 in depth of the HIVE's base (y): the length of each side frame's floor bar. */
    const val FRAME_HALF_Y = 19.475
    /** GUESS: the width of a floor bar, in toward the middle. The manual draws the bar, not its thickness. */
    const val FRAME_BAR = 2.0

    /**
     * The two floor bars of the HIVE frame. The crossbar is about 44 in up and the strips in the width
     * direction are under the TILES, so a robot (29 in at most) can drive along y between the side
     * frames and meets only these bars.
     */
    val frame = listOf(
        SimBox("HIVE frame", CENTER - FRAME_HALF_X, CENTER - FRAME_HALF_Y, CENTER - FRAME_HALF_X + FRAME_BAR, CENTER + FRAME_HALF_Y),
        SimBox("HIVE frame", CENTER + FRAME_HALF_X - FRAME_BAR, CENTER - FRAME_HALF_Y, CENTER + FRAME_HALF_X, CENTER + FRAME_HALF_Y))

    // ---- The FLOWERS (section 9.7)

    /** GUESS: how wide a FLOWER is along the wall. */
    const val FLOWER_WIDTH = 4.3
    /** GUESS: how far a FLOWER reaches from the wall into the field. */
    const val FLOWER_DEPTH = 4.7

    /**
     * The four FLOWERS at the wall. Their places are the team's own, from the FIELD CAD
     * ([FlowerZones]: 0.5942 m along the wall from its middle, 0.0647 m in from it); the footprint is a GUESS.
     */
    val flowers: List<SimBox> = FlowerZones.of(SIZE * INCH, 0.25).map { zone ->
        val x = zone[0] / INCH
        val y = zone[1] / INCH
        val w = FLOWER_WIDTH / 2
        val onSideWall = min(x, SIZE - x) < min(y, SIZE - y)
        when {
            onSideWall && x < CENTER -> SimBox("FLOWER", 0.0, y - w, FLOWER_DEPTH, y + w)
            onSideWall -> SimBox("FLOWER", SIZE - FLOWER_DEPTH, y - w, SIZE, y + w)
            y < CENTER -> SimBox("FLOWER", x - w, 0.0, x + w, FLOWER_DEPTH)
            else -> SimBox("FLOWER", x - w, SIZE - FLOWER_DEPTH, x + w, SIZE)
        }
    }

    /** Everything a robot can run into. */
    val obstacles: List<SimBox> = frame + flowers

    // ---- The LOADING ZONES (section 9.3)

    /** 23 in along the wall (y) and 11 in deep (x). Red's is against the left wall. */
    const val ZONE_LENGTH = 23.0
    const val ZONE_DEPTH = 11.0
    /**
     * The manual puts red's between tile seams 4 and 5 of the 144 in FIELD, 24 to 48 in past the middle;
     * on the 141.5 FIELD that is measured from the middle too, so red's starts at 94.75 (the seam would
     * be at 118.75, the zone ends 1 in short of it at 117.75). Blue's is the same turned half way round.
     */
    private const val ZONE_START = CENTER + 24.0
    private val zones = mapOf(
        SimAlliance.RED to SimBox("red LOADING ZONE", 0.0, ZONE_START, ZONE_DEPTH, ZONE_START + ZONE_LENGTH),
        SimAlliance.BLUE to SimBox("blue LOADING ZONE", SIZE - ZONE_DEPTH, SIZE - ZONE_START - ZONE_LENGTH, SIZE, SIZE - ZONE_START))
    fun zone(alliance: SimAlliance) = zones.getValue(alliance)

    // ---- The raised CELLS (section 9.6, figures 9-9, 9-10, 9-11)

    /** The HIVE centers sit this far either side of the middle: red's on the left, blue's on the right. */
    const val HIVE_OFFSET_X = 12.75
    fun hiveX(alliance: SimAlliance) = if (alliance == SimAlliance.RED) CENTER - HIVE_OFFSET_X else CENTER + HIVE_OFFSET_X

    /** The arm is tilted 30 degrees about a pivot 43.95 in up, over y = [CENTER]. */
    const val PIVOT_Z = 43.95
    /**
     * The mouth of a raised CELL is a 14 x 20 in opening, 20 in wide in x about the HIVE center. Its bottom
     * lip is 53.5 in up and 19.27 in from y = [CENTER] outward, the top lip 65.6 in up and 12.27 in outward.
     * (Derived: the arm's end is 21.46 in from the pivot and 1.36 in below the pivot line, at 30 degrees.)
     */
    const val MOUTH_WIDTH = 20.0
    private const val LOW_OUT = 19.27
    private const val LOW_Z = 53.5
    private const val TOP_OUT = 12.27
    private const val TOP_Z = 65.6
    /** GUESS: how far down its slope, below the low lip, the CELL's face reaches. A ball that meets it is short. */
    const val FACE_DEPTH = 14.0
    /** The mouth's depth, up its slope. */
    val MOUTH_LENGTH = hypot(LOW_OUT - TOP_OUT, TOP_Z - LOW_Z)

    /** A raised CELL sits on [AUDIENCE] (low y) or [FAR] (high y) of y = [CENTER]. At the start red's is on the first, blue's on the second. */
    const val AUDIENCE = -1
    const val FAR = 1
    fun startSide(alliance: SimAlliance) = if (alliance == SimAlliance.RED) AUDIENCE else FAR

    fun lipY(side: Int, low: Boolean) = CENTER + side * (if (low) LOW_OUT else TOP_OUT)
    fun lipZ(low: Boolean) = if (low) LOW_Z else TOP_Z
    fun mouthCenterY(side: Int) = (lipY(side, true) + lipY(side, false)) / 2
    val mouthCenterZ = (LOW_Z + TOP_Z) / 2

    // ---- The balls and the weight that tips a HIVE

    const val POLLEN_RADIUS = 1.4
    /** NECTAR, section 10.3 and figure 10-2: each raised CELL starts holding 3. */
    const val START_NECTAR = 3

    // ---- Where a shot goes

    private fun floorTime(z0: Double, vz: Double) = (vz + sqrt(vz * vz + 2 * GRAVITY * max(0.0, z0 - POLLEN_RADIUS))) / GRAVITY

    /** The time the ground track leaves the FIELD, or [Double.MAX_VALUE] if it does not. */
    private fun leaveTime(p: Double, v: Double) = when {
        v > 1e-9 -> (SIZE - p) / v
        v < -1e-9 -> -p / v
        else -> Double.MAX_VALUE
    }

    /**
     * What a ball launched from ([x0], [y0], [z0]) at ([vx], [vy], [vz]) in/s (no drag) does, with the
     * raised CELL of each HIVE on the given sides. It is "in" when its path crosses the mouth from outside
     * with the whole ball (radius [POLLEN_RADIUS]) inside the edges. A ball that crosses the mouth's plane
     * on the lip is not in; it hit the CELL's face and is reported as short (low lip), long (top lip) or
     * wide; one that meets the CELL's face below the mouth is short. Otherwise it is followed to where it first comes down to the floor or leaves the FIELD (over
     * the wall, whatever the wall's height), and reported short, long or wide of the nearer raised mouth.
     * Not modelled: the side frames, the arms and the crossbar, and any bounce.
     */
    fun flight(x0: Double, y0: Double, z0: Double, vx: Double, vy: Double, vz: Double, redSide: Int, blueSide: Int): SimFlight {
        val r = POLLEN_RADIUS
        val g = GRAVITY
        val tFloor = floorTime(z0, vz)
        val tEnd = min(tFloor, min(leaveTime(x0, vx), leaveTime(y0, vy)))
        var best: SimFlight? = null
        for (alliance in SimAlliance.values()) {
            val side = if (alliance == SimAlliance.RED) redSide else blueSide
            val ay = lipY(side, true); val az = LOW_Z
            val ty = (lipY(side, false) - ay) / MOUTH_LENGTH
            val tz = (TOP_Z - LOW_Z) / MOUTH_LENGTH
            // The outward normal, in (y, z): away from y = CENTER and up.
            val ny = side * tz
            val nz = abs(ty)
            val a = -g * nz / 2
            val b = vy * ny + vz * nz
            val c = (y0 - ay) * ny + (z0 - az) * nz
            val roots = quadratic(a, b, c)
            for (t in roots) {
                if (t <= 0 || t >= tEnd) continue
                if (vy * ny + (vz - g * t) * nz >= 0) continue
                val x = x0 + vx * t
                val y = y0 + vy * t
                val z = z0 + vz * t - g * t * t / 2
                val s = (y - ay) * ty + (z - az) * tz
                val across = x - hiveX(alliance)
                if (s < -FACE_DEPTH || s > MOUTH_LENGTH || abs(across) > MOUTH_WIDTH / 2) continue
                if (best != null && t >= best.seconds) continue
                val where = "at %.1f, %.1f".format(x, y)
                best = when {
                    abs(across) > MOUTH_WIDTH / 2 - r -> SimFlight(SimShotResult.WIDE, x, y, t, alliance, "hit the side of the ${alliance.text} CELL's mouth")
                    s < 0 -> SimFlight(SimShotResult.SHORT, x, y, t, alliance, "hit the face of the ${alliance.text} CELL below its mouth $where")
                    s < r -> SimFlight(SimShotResult.SHORT, x, y, t, alliance, "hit the ${alliance.text} CELL's low lip $where")
                    s > MOUTH_LENGTH - r -> SimFlight(SimShotResult.LONG, x, y, t, alliance, "hit the ${alliance.text} CELL's top lip $where")
                    else -> SimFlight(SimShotResult.IN, x, y, t, alliance, "in the ${alliance.text} HIVE")
                }
            }
        }
        best?.let { return it }
        val x = (x0 + vx * tEnd).coerceIn(0.0, SIZE)
        val y = (y0 + vy * tEnd).coerceIn(0.0, SIZE)
        val gone = tEnd < tFloor
        val note = (if (gone) "left the field" else "came down") + " at %.1f, %.1f".format(x, y)
        val vh = hypot(vx, vy)
        if (vh < 1e-6) return SimFlight(SimShotResult.SHORT, x, y, tEnd, null, note)
        // The mouth the shot was aimed at: the one in the direction closest to it.
        val dx = vx / vh; val dy = vy / vh
        var target = SimAlliance.RED
        var cosBest = -2.0
        for (alliance in SimAlliance.values()) {
            val side = if (alliance == SimAlliance.RED) redSide else blueSide
            val mx = hiveX(alliance) - x0; val my = mouthCenterY(side) - y0
            val cosine = (mx * dx + my * dy) / max(1e-9, hypot(mx, my))
            if (cosine > cosBest) { cosBest = cosine; target = alliance }
        }
        val side = if (target == SimAlliance.RED) redSide else blueSide
        val mx = hiveX(target) - x0; val my = mouthCenterY(side) - y0
        val along = (x - x0) * dx + (y - y0) * dy
        val aimedAlong = mx * dx + my * dy
        val off = (x - x0) * -dy + (y - y0) * dx
        val aimedOff = mx * -dy + my * dx
        val result = when {
            abs(off - aimedOff) > MOUTH_WIDTH / 2 -> SimShotResult.WIDE
            along < aimedAlong -> SimShotResult.SHORT
            else -> SimShotResult.LONG
        }
        return SimFlight(result, x, y, tEnd, null, note)
    }

    private fun quadratic(a: Double, b: Double, c: Double): DoubleArray {
        if (abs(a) < 1e-12) return if (abs(b) < 1e-12) DoubleArray(0) else doubleArrayOf(-c / b)
        val d = b * b - 4 * a * c
        if (d < 0) return DoubleArray(0)
        val q = sqrt(d)
        return doubleArrayOf((-b - q) / (2 * a), (-b + q) / (2 * a))
    }

    /** The exit speed (in/s) at which a ball is launched [angleDeg] up at [launchHeight] through the middle of a raised mouth. */
    fun speedToMouthCenter(from: SimPose, alliance: SimAlliance, side: Int, launchHeight: Double, angleDeg: Double,
        yawDeg: Double, exitOffset: Double): Double {
        val aim = from.h + Math.toRadians(yawDeg)
        val ex = from.x + exitOffset * cos(aim)
        val ey = from.y + exitOffset * sin(aim)
        val range = (hiveX(alliance) - ex) * cos(aim) + (mouthCenterY(side) - ey) * sin(aim)
        val up = Math.toRadians(angleDeg)
        val rise = mouthCenterZ - launchHeight
        val denominator = 2 * cos(up) * cos(up) * (range * kotlin.math.tan(up) - rise)
        require(range > 0 && denominator > 0) { "No launch speed at %.0f deg reaches the mouth from here".format(angleDeg) }
        return sqrt(GRAVITY * range * range / denominator)
    }

    /** Where the team's shooter preset is assumed to have been tuned: red's far parking start, facing the wall. */
    val tunedFrom = SimPose(58.4934, 9.0389, Math.toRadians(-90.0))

    /**
     * Flywheel speed to ball speed. GUESS, calibrated: it assumes the team's preset ([ShooterSubsystem.DEFAULT_SHOOTER_PRESET]
     * of [ShooterSubsystem.MAX_MOTOR_RPM]) was tuned to score from [tunedFrom], so a ball shot at that RPM from
     * there goes through the middle of red's raised mouth. Nothing else about the real shooter's speed is known.
     */
    fun calibratedSpeedPerRpm(launchHeight: Double, angleDeg: Double, yawDeg: Double, exitOffset: Double): Double =
        speedToMouthCenter(tunedFrom, SimAlliance.RED, startSide(SimAlliance.RED), launchHeight, angleDeg, yawDeg, exitOffset) /
            (ShooterSubsystem.DEFAULT_SHOOTER_PRESET * ShooterSubsystem.MAX_MOTOR_RPM)
}

/**
 * What one HIVE holds in its raised CELL, and which side that is on. It tips when its weight reaches the
 * limit: the field setup guide calibrates each to tip at 8 POLLEN, or 3 NECTAR + 3 POLLEN, but not at
 * 7 POLLEN or 3 NECTAR + 2 POLLEN. After a tip the CELL is empty and the other side is raised, empty.
 */
class SimHive(val alliance: SimAlliance, private val params: SimParams) {
    var side = SimField.startSide(alliance); private set
    var pollen = 0; private set
    var nectar = SimField.START_NECTAR; private set

    val weight get() = pollen * params.pollenWeight + nectar * params.nectarWeight

    /** One POLLEN in the mouth. True when that tipped the HIVE. */
    fun add(): Boolean {
        pollen++
        if (weight < params.tipWeight) return false
        side = -side
        pollen = 0
        nectar = 0
        return true
    }
}
