package org.firstinspires.ftc.teamcode.sim

import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.autodog.FlowerZones
import java.util.Locale

class SimCheck(val label: String, val ok: Boolean, val value: String)

/** One run as the replay page reads it (src/test/resources/sim/replay.html). Inches and radians. */
class SimTrace(
    val id: String, val title: String, val description: String, val opMode: String, val alliance: String,
    private val world: SimWorld,
) {
    private val startBalls = world.balls.map { it.id to it.color }
    private val samples = mutableListOf<String>()
    private val plan = mutableListOf<List<Double>>()
    val checks = mutableListOf<SimCheck>()
    private var nextAt = 0.0
    private var stage = ""

    fun check(label: String, ok: Boolean, value: String) { checks += SimCheck(label, ok, value) }
    val failures get() = checks.filter { !it.ok }.map { "$title: ${it.label} (${it.value})" }

    fun addPath(path: Path) {
        for (i in 0..40) path.get(i / 40.0).let { plan += listOf(it.x(), it.y()) }
    }

    /** Call every loop; keeps 25 samples per second. */
    fun record(stage: String, target: Double, aim: Pair<Double, Double>?) {
        if (stage != this.stage) world.event("phase", stage)
        this.stage = stage
        if (world.t < nextAt) return
        nextAt = world.t + 0.04
        samples += sample(stage, target, aim)
    }

    fun sample(stage: String, target: Double, aim: Pair<Double, Double>?): String {
        val p = world.pose
        val b = world.believed
        return json(linkedMapOf(
            "t" to world.t, "x" to p.x, "y" to p.y, "h" to p.h, "px" to b.x, "py" to b.y, "ph" to b.h,
            "w" to listOf("driveFL", "driveFR", "driveBL", "driveBR").map(world::work),
            "rpm" to world.rpm, "target" to target, "blocker" to if (world.blocker > 0.9) 1 else 0,
            "intake" to world.work("intake1"), "volts" to world.volts, "stage" to stage,
            "aim" to aim?.toList(), "b" to world.balls.map { listOf(it.id, it.x, it.y) },
            "c" to listOf(world.redHive.side, world.blueHive.side)))
    }

    fun toJson(withSamples: Boolean = true): String = json(linkedMapOf(
        "id" to id, "title" to title, "description" to description, "opMode" to opMode, "alliance" to alliance,
        "duration" to world.t,
        "checks" to checks.map { mapOf("label" to it.label, "ok" to it.ok, "value" to it.value) },
        "events" to events(world.events),
        "field" to mapOf("size" to SimWorld.FIELD, "flowers" to
            FlowerZones.of(SimWorld.FIELD * INCH, 0.25).map { zone -> zone.map { it / INCH } },
            "boxes" to SimField.obstacles.map { listOf(it.x0, it.y0, it.x1, it.y1, it.name) },
            "zones" to SimAlliance.values().map { a -> SimField.zone(a).let { mapOf("alliance" to a.text, "box" to listOf(it.x0, it.y0, it.x1, it.y1)) } },
            "base" to listOf(SimField.CENTER - SimField.FRAME_HALF_X, SimField.CENTER - SimField.FRAME_HALF_Y,
                SimField.CENTER + SimField.FRAME_HALF_X, SimField.CENTER + SimField.FRAME_HALF_Y),
            "mouths" to SimAlliance.values().map { a ->
                mapOf("alliance" to a.text, "x0" to SimField.hiveX(a) - SimField.MOUTH_WIDTH / 2, "x1" to SimField.hiveX(a) + SimField.MOUTH_WIDTH / 2,
                    "audience" to listOf(SimField.lipY(SimField.AUDIENCE, true), SimField.lipY(SimField.AUDIENCE, false)),
                    "far" to listOf(SimField.lipY(SimField.FAR, true), SimField.lipY(SimField.FAR, false)))
            }),
        "robot" to mapOf("length" to world.params.length, "width" to world.params.width),
        "balls" to startBalls.map { mapOf("id" to it.first, "color" to it.second.toString()) },
        "plan" to plan,
        "landings" to landings(world.landings),
        "shotsIn" to world.shotsIn, "tips" to world.tips,
        "samples" to if (withSamples) samples.map(::Raw) else emptyList<Any>()))

    companion object {
        private const val INCH = 0.0254

        /** Text that is JSON already. */
        class Raw(val text: String)

        fun events(list: List<SimEvent>) = list.map { mapOf("t" to it.t, "type" to it.type, "text" to it.text) }

        fun landings(list: List<SimLanding>) = list.map { listOf(it.t, it.x, it.y, it.result.text, it.hive?.text, it.shot) }

        fun json(v: Any?): String = when (v) {
            null -> "null"
            is Raw -> v.text
            is Double -> if (v.isFinite()) String.format(Locale.ROOT, "%.4f", v).trimEnd('0').trimEnd('.') else "null"
            is Number, is Boolean -> v.toString()
            is Map<*, *> -> v.entries.joinToString(",", "{", "}") { json(it.key.toString()) + ":" + json(it.value) }
            is Iterable<*> -> v.joinToString(",", "[", "]") { json(it) }
            else -> buildString {
                append('"')
                for (c in v.toString()) when {
                    c == '"' || c == '\\' -> append('\\').append(c)
                    // "<" too: the text goes into a <script> of the replay page.
                    c < ' ' || c == '<' -> append(String.format(Locale.ROOT, "\\u%04x", c.code))
                    else -> append(c)
                }
                append('"')
            }
        }
    }
}
