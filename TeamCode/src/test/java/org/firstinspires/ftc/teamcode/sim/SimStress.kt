package org.firstinspires.ftc.teamcode.sim

import org.firstinspires.ftc.teamcode.autos.BluePreloadParkClose
import org.firstinspires.ftc.teamcode.autos.BluePreloadParkFar
import org.firstinspires.ftc.teamcode.autos.BlueAutoDogTest
import org.firstinspires.ftc.teamcode.autos.GuardedAuto
import org.firstinspires.ftc.teamcode.autos.RedAutoDogTest
import org.firstinspires.ftc.teamcode.autos.RedPreloadParkClose
import org.firstinspires.ftc.teamcode.autos.RedPreloadParkFar
import org.firstinspires.ftc.teamcode.autos.old.BackupAutoBlueLeft
import org.firstinspires.ftc.teamcode.autos.old.BackupAutoRedLeft
import org.firstinspires.ftc.teamcode.autos.old.BasicBlueAuto
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzAuto
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzAutoBlue
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzRed1_5
import java.util.SplittableRandom
import kotlin.math.exp
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Stress test of the autos: each is run many times with small random changes to everything the simulator had to
 * guess, to see how often it finishes, fires, tips the HIVE and parks, and which guess matters most.
 * [StressTable] is the one list of unknowns and their ranges. Run it with tools/sim/stress.sh.
 */

/** What one run starts from: the simulator's parameters, where the robot is really set down, the camera's tilt. */
class StressBuild {
    var params = SimParams()
    var forward = 0.0
    var left = 0.0
    var turnRad = 0.0
    var pitchDeg = 0.0
    val placement get() = SimPose(forward, left, turnRad)
}

/**
 * One unknown. A run draws [u] from 0 to 1 and the value is [low] to [high] (log scale when [log]).
 * [nominal] is what the simulator assumes, and is what "everything nominal" uses. [shotOnly] marks the
 * unknowns that only decide whether a shot lands in the HIVE.
 */
class StressUnknown(
    val id: String, val label: String, val unit: String, val low: Double, val high: Double, val nominal: Double,
    val why: String, val log: Boolean = false, val shotOnly: Boolean = false, val apply: (StressBuild, Double) -> Unit,
) {
    fun value(u: Double) = if (log) exp(ln(low) + u * (ln(high) - ln(low))) else low + u * (high - low)
}

object StressTable {
    private val base = SimParams()
    private fun wheel(i: Int, name: String) = StressUnknown("wheel$i", "$name wheel strength", "x", 0.93, 1.07, 1.0,
        "Motors and wheels differ by a few percent.") { b, v -> b.params = b.params.copy(wheelStrength = b.params.wheelStrength.toMutableList().also { it[i] = v }) }

    /** Everything that is varied, in the order the random numbers are drawn. Changing it changes every run. */
    val unknowns: List<StressUnknown> = listOf(
        StressUnknown("startForward", "Set down forward or back", "in", -1.0, 1.0, 0.0,
            "A robot placed by hand on tape is within about an inch.") { b, v -> b.forward = v },
        StressUnknown("startLeft", "Set down left or right", "in", -1.0, 1.0, 0.0,
            "A robot placed by hand on tape is within about an inch.") { b, v -> b.left = v },
        StressUnknown("startTurn", "Set down crooked", "deg", -2.0, 2.0, 0.0,
            "Eyeballing a heading against the wall is good to about 2 degrees.") { b, v -> b.turnRad = Math.toRadians(v) },
        StressUnknown("battery", "Battery voltage", "V", 11.5, 13.2, base.batteryOpenVolts,
            "A tired battery to a fresh one.") { b, v -> b.params = b.params.copy(batteryOpenVolts = v) },
        StressUnknown("flywheelPerVolt", "Flywheel speed per volt", "x estimate", 0.88, 1.12, 1.0,
            "kV is the team's estimate and was never measured; 12% is generous.") { b, v -> b.params = b.params.copy(shooterRpmPerVolt = base.shooterRpmPerVolt * v) },
        StressUnknown("spinUp", "Flywheel spin-up time", "s", 0.06, 1.5, base.shooterTau,
            "From what the controller assumes (0.06 s) to a heavy flywheel (1.5 s); drawn on a log scale.", log = true) { b, v -> b.params = b.params.copy(shooterTau = v) },
        StressUnknown("ballDrop", "Flywheel speed lost per ball", "share", 0.05, 0.20, base.shotDropFraction,
            "A ball takes some of the wheels' speed; how much is not known.") { b, v -> b.params = b.params.copy(shotDropFraction = v) },
        StressUnknown("speedUp", "Drive speed-up time", "s", 0.1, 0.5, base.driveTau,
            "How fast the robot reaches the commanded speed was never measured; turning follows in proportion.") { b, v ->
            b.params = b.params.copy(driveTau = v, turnTau = base.turnTau * (v / base.driveTau)) },
        StressUnknown("turnRadius", "Wheel spacing (turn radius)", "in", 11.0, 16.0, base.turnRadius,
            "Half the track plus half the wheelbase; the robot has not been measured.") { b, v -> b.params = b.params.copy(turnRadius = v) },
        StressUnknown("grip", "Wheel grip", "in/s²", 165.0, 400.0, base.gripAccel,
            "Tile and wheel friction were never measured.") { b, v -> b.params = b.params.copy(gripAccel = v) },
        StressUnknown("length", "Robot length", "in", 15.0, 18.0, base.length,
            "Up to the 18 in frame limit; not yet measured.") { b, v -> b.params = b.params.copy(length = v) },
        StressUnknown("width", "Robot width", "in", 15.0, 18.0, base.width,
            "Up to the 18 in frame limit; not yet measured.") { b, v -> b.params = b.params.copy(width = v) },
        StressUnknown("loop", "Control loop time", "s", 0.010, 0.040, base.loopSeconds,
            "A fast loop to a slow one with camera and logging.") { b, v -> b.params = b.params.copy(loopSeconds = v) },
        StressUnknown("stall", "Stall length, once every 2 s", "s", 0.0, 0.20, 0.0,
            "Garbage collection, the camera or the hub now and then hold up one pass.") { b, v -> b.params = b.params.copy(loopStallSeconds = v, loopStallEvery = 2.0) },
        StressUnknown("cameraDelay", "Ball camera delay", "s", 0.03, 0.15, base.cameraLatencySeconds,
            "Exposure, USB and processing; the real delay is not measured.") { b, v -> b.params = b.params.copy(cameraLatencySeconds = v) },
        StressUnknown("cameraTilt", "Ball camera tilt error", "deg", -3.0, 3.0, 0.0,
            "The mount's angle is a placeholder in AutoDogTuning.") { b, v -> b.pitchDeg = v },
        StressUnknown("odometry", "Odometry scale error", "share", -0.02, 0.02, 0.0,
            "Pod wheel size and tuning are good to about 2%.") { b, v -> b.params = b.params.copy(odometryScale = v) },
        wheel(0, "Front-left"), wheel(1, "Front-right"), wheel(2, "Back-left"), wheel(3, "Back-right"),
        StressUnknown("feed", "Feed time per ball", "s", 0.2, 0.6, base.feedSecondsPerBall,
            "How long the intake takes to push one ball through is not measured.") { b, v -> b.params = b.params.copy(feedSecondsPerBall = v) },
        StressUnknown("launchAngle", "Launch angle error", "deg", -3.0, 3.0, 0.0,
            "Only decides whether a shot lands in the HIVE; the angle is a guess.", shotOnly = true) { b, v -> b.params = b.params.copy(launchAngleDeg = base.launchAngleDeg + v) },
        StressUnknown("launchSpeed", "Launch speed", "x guess", 0.95, 1.05, 1.0,
            "Only decides whether a shot lands in the HIVE; calibrated, not measured.", shotOnly = true) { b, v -> b.params = b.params.copy(shotSpeedPerRpm = base.shotSpeedPerRpm * v) },
    )

    val nominal = DoubleArray(unknowns.size) { unknowns[it].nominal }

    fun values(u: DoubleArray) = DoubleArray(unknowns.size) { unknowns[it].value(u[it]) }

    fun build(values: DoubleArray, seed: Long): StressBuild {
        val b = StressBuild()
        b.params = b.params.copy(seed = seed)
        for (i in unknowns.indices) unknowns[i].apply(b, values[i])
        return b
    }

    /** The same numbers for every auto: run [index] of a stress with this [master] seed. */
    fun seed(master: Long, index: Int): Long {
        var z = master + (index + 1) * -0x61c8864680b583ebL
        z = (z xor (z ushr 30)) * -0x40a7b892e31b1a47L
        z = (z xor (z ushr 27)) * -0x6b2fb644ecceee15L
        return z xor (z ushr 31)
    }

    fun draw(seed: Long): DoubleArray = SplittableRandom(seed).let { r -> DoubleArray(unknowns.size) { r.nextDouble() } }
}

/** An auto under test, with what the real field would have on it for this auto. */
class StressAuto(
    val id: String, val title: String, val type: Class<out GuardedAuto>, val alliance: SimAlliance,
    /** The balls it should fire; null when it has no shot. */
    val fires: Int?, val balls: List<SimBall> = emptyList(),
)

object StressAutos {
    private val preload = SimParams().preload
    private fun mirror(balls: List<SimBall>) = balls.map { SimBall(it.id, it.color, SimWorld.FIELD - it.x, SimWorld.FIELD - it.y) }
    private val chase = listOf(Triple(40.0, 30.0, 'Y'), Triple(30.0, 48.0, 'R'), Triple(45.0, 62.0, 'Y'), Triple(95.0, 40.0, 'Y'))
        .mapIndexed { i, (x, y, c) -> SimBall(i + 1, c, x, y) }
    private val corner = listOf(9.0 to 9.0, 5.0 to 7.0).mapIndexed { i, (x, y) -> SimBall(i + 1, 'Y', x, y) }

    val red = listOf(
        StressAuto("RedPreloadParkClose", "Red preload, park close", RedPreloadParkClose::class.java, SimAlliance.RED, preload),
        StressAuto("RedPreloadParkFar", "Red preload, park far", RedPreloadParkFar::class.java, SimAlliance.RED, preload),
        StressAuto("RedAutoDogTest", "Auto dog: red preload, chase, park", RedAutoDogTest::class.java, SimAlliance.RED, preload, chase),
        StressAuto("BackupAutoRedLeft", "Backup: red left", BackupAutoRedLeft::class.java, SimAlliance.RED, null),
        StressAuto("BioBuzzRed1_5", "Old: red shoot, collect, shoot", BioBuzzRed1_5::class.java, SimAlliance.RED, 4, corner),
        StressAuto("BioBuzzAuto", "Old: basic red", BioBuzzAuto::class.java, SimAlliance.RED, preload),
        StressAuto("BasicBlueAuto", "Old: basic blue", BasicBlueAuto::class.java, SimAlliance.BLUE, preload),
    )

    /** The blue autos that are the red ones turned by 180 degrees, by the red one's id. BasicBlueAuto is not an exact twin of BioBuzzAuto (its parking spot differs). */
    val blueTwins: Map<String, StressAuto> = listOf(
        "BioBuzzAuto" to red.last(),
        "RedPreloadParkClose" to StressAuto("BluePreloadParkClose", "Blue preload, park close", BluePreloadParkClose::class.java, SimAlliance.BLUE, preload),
        "RedPreloadParkFar" to StressAuto("BluePreloadParkFar", "Blue preload, park far", BluePreloadParkFar::class.java, SimAlliance.BLUE, preload),
        "RedAutoDogTest" to StressAuto("BlueAutoDogTest", "Auto dog: blue preload, chase, park", BlueAutoDogTest::class.java, SimAlliance.BLUE, preload, mirror(chase)),
        "BackupAutoRedLeft" to StressAuto("BackupAutoBlueLeft", "Backup: blue left", BackupAutoBlueLeft::class.java, SimAlliance.BLUE, null),
        "BioBuzzRed1_5" to StressAuto("BioBuzzAutoBlue", "Old: blue shoot, collect, shoot", BioBuzzAutoBlue::class.java, SimAlliance.BLUE, 4, mirror(corner)),
    ).toMap()
}

/** What one run came to. [u] and [values] are the unknowns it drew and applied. */
class StressResult(
    val auto: String, val label: String, val seed: Long, val u: DoubleArray, val values: DoubleArray,
    val finished: Boolean, val finishedAt: Double, val shots: Int, val fired: Boolean?, val shotsIn: Int, val tips: Int,
    val parked: Boolean, val parkedClear: Boolean, val left: Boolean, val clean: Boolean, val wallHit: Double, val obstacleHit: Double,
    val pickups: Int, val error: String,
) {
    val tipped get() = tips > 0
    /** Finished, parked and (when the auto shoots) fired everything. Does not depend on where the shots land. */
    val ok get() = finished && parked && fired != false
    val points get() = (if (left) LEAVE else 0) + (if (parked) PARK else 0) + TIP * tips

    companion object {
        const val LEAVE = 3
        const val PARK = 5
        const val TIP = 20
        /** The robot counts as having left when it ended at least this far from where it started, in. */
        const val LEFT_INCHES = 12.0
        /** Hits above these speeds, in/s, are not clean. */
        const val WALL_LIMIT = 15.0
        const val OBSTACLE_LIMIT = 5.0
    }
}

object StressRun {
    /** Runs one auto in one world. [u] only labels the run; the world is built from [values]. */
    fun run(auto: StressAuto, label: String, seed: Long, u: DoubleArray, values: DoubleArray): StressResult {
        val build = StressTable.build(values, seed)
        var start: SimPose? = null
        val sim = SimAuto(auto.type, build.params, auto.balls.map { SimBall(it.id, it.color, it.x, it.y) }, build.placement, build.pitchDeg, eachLoop = { if (start == null) start = it.world.pose }, reuseStart = true)
        return try {
            sim.run(auto.title, "", auto.alliance.text, auto.id)
            val w = sim.world
            val from = start ?: w.pose
            val parked = w.inLoadingZone(auto.alliance)
            StressResult(auto.id, label, seed, u, values, sim.finishedAt != null, sim.finishedAt ?: Double.NaN, w.shots,
                auto.fires?.let { w.shots >= it }, w.shotsIn, w.tips, parked, w.parked(auto.alliance),
                hypot(w.pose.x - from.x, w.pose.y - from.y) >= StressResult.LEFT_INCHES,
                w.hardestWallHit <= StressResult.WALL_LIMIT && w.hardestObstacleHit <= StressResult.OBSTACLE_LIMIT,
                w.hardestWallHit, w.hardestObstacleHit, w.pickups, sim.error ?: "")
        } catch (e: Throwable) {
            StressResult(auto.id, label, seed, u, values, false, Double.NaN, 0, auto.fires?.let { false }, 0, 0,
                false, false, false, false, Double.NaN, Double.NaN, 0, "${e.javaClass.simpleName}: ${e.message}".replace('\n', ' ').take(160))
        }
    }

    fun random(auto: StressAuto, master: Long, index: Int): StressResult {
        val seed = StressTable.seed(master, index)
        val u = StressTable.draw(seed)
        return run(auto, "random $index", seed, u, StressTable.values(u))
    }

    /** Everything nominal except unknown [which] at its [high] or low end; [which] -1 is everything nominal. */
    fun oneAtATime(auto: StressAuto, master: Long, which: Int, high: Boolean): StressResult {
        val values = StressTable.nominal.copyOf()
        val name = if (which < 0) "nominal" else StressTable.unknowns[which].let {
            values[which] = if (high) it.high else it.low
            it.id + if (high) " high" else " low"
        }
        return run(auto, "one at a time: $name", master, DoubleArray(values.size) { Double.NaN }, values)
    }
}

/** Counting, intervals and the three-way split of a parameter's range. Pure functions. */
object StressStats {
    /** The 95% Wilson score interval for [k] of [n], as lower to upper. */
    fun wilson(k: Int, n: Int, z: Double = 1.96): Pair<Double, Double> {
        if (n == 0) return 0.0 to 1.0
        val p = k.toDouble() / n
        val d = 1 + z * z / n
        val center = (p + z * z / (2 * n)) / d
        val half = z * sqrt(p * (1 - p) / n + z * z / (4.0 * n * n)) / d
        return max(0.0, center - half) to min(1.0, center + half)
    }

    /** The mean of [y] in the lowest, middle and highest third of 0 to 1 for [u]; NaN for a third with no run. */
    fun thirds(u: DoubleArray, y: DoubleArray): DoubleArray {
        val sum = DoubleArray(3); val count = IntArray(3)
        for (i in u.indices) { val b = min(2, (u[i] * 3).toInt()); sum[b] += y[i]; count[b]++ }
        return DoubleArray(3) { if (count[it] == 0) Double.NaN else sum[it] / count[it] }
    }

    /** Largest minus smallest of the values that are numbers; 0 when fewer than two are. */
    fun spread(v: DoubleArray): Double {
        val x = v.filter { !it.isNaN() }
        return if (x.size < 2) 0.0 else x.max() - x.min()
    }

    /**
     * How big a spread appears by chance alone: shuffles [y] [shuffles] times, splits it into thirds of the
     * sizes [u] has, and returns the [quantile] of the spreads. The same [seed] gives the same number.
     */
    fun noise(u: DoubleArray, y: DoubleArray, seed: Long, shuffles: Int = 300, quantile: Double = 0.95): Double {
        if (y.size < 3) return 0.0
        val rng = java.util.Random(seed)
        val order = DoubleArray(y.size) { y[it] }
        val spreads = DoubleArray(shuffles) {
            for (i in order.indices.reversed()) { val j = rng.nextInt(i + 1); val t = order[i]; order[i] = order[j]; order[j] = t }
            spread(thirds(u, order))
        }
        spreads.sort()
        return spreads[min(shuffles - 1, Math.ceil(quantile * shuffles).toInt() - 1).coerceAtLeast(0)]
    }
}

/** Turns the runs into the compact summary the replay page and stress.json carry. */
object StressReport {
    private fun r3(v: Double) = if (v.isNaN()) null else Math.round(v * 1000) / 1000.0

    private fun rate(k: Int, n: Int) = StressStats.wilson(k, n).let { listOf(k, n, r3(it.first), r3(it.second)) }

    private val metrics = listOf<Pair<String, (StressResult) -> Double>>(
        "ok" to { if (it.ok) 1.0 else 0.0 }, "tip" to { if (it.tipped) 1.0 else 0.0 })

    /**
     * [random] are the random runs of one auto; [oat] the one-at-a-time runs by unknown index then 0 low or 1 high,
     * and [nominal] the run with everything nominal.
     */
    fun auto(auto: StressAuto, master: Long, random: List<StressResult>, oat: Array<Array<StressResult>>, nominal: StressResult): Map<String, Any?> {
        val n = random.size
        val rates = linkedMapOf<String, Any?>(
            "finished" to rate(random.count { it.finished }, n),
            "fired" to auto.fires?.let { rate(random.count { it.fired == true }, n) },
            "tipped" to rate(random.count { it.tipped }, n),
            "parked" to rate(random.count { it.parked }, n),
            "clean" to rate(random.count { it.clean }, n),
            "ok" to rate(random.count { it.ok }, n))
        val points = random.map { it.points.toDouble() }
        val mean = if (n == 0) 0.0 else points.sum() / n
        val imp = linkedMapOf<String, Any?>()
        for ((name, f) in metrics) {
            val y = DoubleArray(n) { f(random[it]) }
            val noise = StressStats.noise(DoubleArray(n) { i -> random[i].u[0] }, y, master xor auto.id.hashCode().toLong() xor name.hashCode().toLong())
            val rows = StressTable.unknowns.indices.map { k ->
                val t = StressStats.thirds(DoubleArray(n) { random[it].u[k] }, y)
                listOf(r3(t[0]), r3(t[1]), r3(t[2]), f(oat[k][0]), f(oat[k][1]))
            }
            imp[name] = linkedMapOf("noise" to r3(noise), "rows" to rows)
        }
        return linkedMapOf(
            "id" to auto.id, "title" to auto.title, "alliance" to auto.alliance.text, "fires" to auto.fires,
            "rates" to rates, "points" to r3(mean),
            "nominal" to linkedMapOf("ok" to nominal.ok, "tip" to nominal.tipped, "finished" to nominal.finished, "parked" to nominal.parked,
                "fired" to nominal.fired, "points" to nominal.points, "finishedAt" to r3(nominal.finishedAt)),
            "imp" to imp)
    }

    fun unknowns(): List<Map<String, Any?>> = StressTable.unknowns.map {
        linkedMapOf("id" to it.id, "label" to it.label, "unit" to it.unit, "low" to it.low, "high" to it.high, "nominal" to it.nominal,
            "log" to it.log, "shotOnly" to it.shotOnly, "why" to it.why)
    }

    val assumptions = listOf(
        "Finished: the routine ended within 30 s.",
        "Fired all: at least 4 balls left the shooter (not for the backup).",
        "Tipped: at least one HIVE tipped in the 30 s. It does not matter whose.",
        "Parked: any part of the robot is in its own alliance's LOADING ZONE at the end (the end is 1 s after the routine finishes, or 30 s).",
        "Clean: no wall hit above ${StressResult.WALL_LIMIT.toInt()} in/s and no hit on the HIVE frame or a FLOWER above ${StressResult.OBSTACLE_LIMIT.toInt()} in/s.",
        "Points: LEAVE ${StressResult.LEAVE} (ended at least ${StressResult.LEFT_INCHES.toInt()} in from the start; this is an assumption), PARK ${StressResult.PARK}, TIP ${StressResult.TIP} for each tip (manual TU15 table 10-2).",
        "Finish, park and fire does not depend on where shots land. Tip does, so it rests on the launch guesses.")

    fun summary(date: String, runs: Int, seed: Long, autos: List<Map<String, Any?>>, blue: List<Map<String, Any?>>, seconds: Long) = linkedMapOf(
        "version" to 1, "date" to date, "runs" to runs, "seed" to seed, "seconds" to seconds,
        "unknowns" to unknowns(), "autos" to autos, "blue" to blue, "assumptions" to assumptions)
}

/** The CSV of every run: one row each, the values it applied and what happened. */
object StressCsv {
    fun header() = (listOf("auto", "run", "seed") + StressTable.unknowns.map { it.id } + listOf("finished", "finishedAt", "shots", "fired", "shotsIn", "tips",
        "parked", "parkedClear", "left", "clean", "wallHit", "obstacleHit", "pickups", "ok", "points", "error")).joinToString(",")

    private fun d(v: Double) = if (v.isNaN()) "" else String.format(java.util.Locale.ROOT, "%.5g", v)

    fun row(r: StressResult) = (listOf(r.auto, r.label, r.seed.toString()) + r.values.map(::d) + listOf(r.finished, d(r.finishedAt), r.shots, r.fired ?: "",
        r.shotsIn, r.tips, r.parked, r.parkedClear, r.left, r.clean, d(r.wallHit), d(r.obstacleHit), r.pickups, r.ok, r.points,
        "\"" + r.error.replace("\"", "'") + "\"")).joinToString(",")
}
