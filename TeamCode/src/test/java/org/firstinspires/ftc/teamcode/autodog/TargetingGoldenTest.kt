package org.firstinspires.ftc.teamcode.autodog

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Replays a run of the Python ball map and selector (BioBuzzAutoDog:
 * python -m autodog.targeting_golden) and checks Targeting.kt agrees after every frame:
 * the same balls under the same ids, and the same aim.
 *
 * If the Python targeting changes, regenerate src/test/resources/autodog/targeting_golden.txt
 * and port the change here.
 */
class TargetingGoldenTest {
    private val tol = 2e-6

    private fun color(token: String): Char? = if (token == "-") null else token[0]

    /** The camera of the replay: a wedge ahead of the robot, out to 2.5 m. */
    private fun inView(rx: Double, ry: Double, th: Double, x: Double, y: Double): Boolean {
        val f = (x - rx) * cos(th) + (y - ry) * sin(th)
        val side = -(x - rx) * sin(th) + (y - ry) * cos(th)
        return f > 0.1 && abs(side) < 1.2 * f && hypot(f, side) < 2.5
    }

    @Test
    fun `the ball map and the selector match the Python replay`() {
        val stream = javaClass.getResourceAsStream("/autodog/targeting_golden.txt")
        assertNotNull("targeting_golden.txt missing from test resources", stream)
        val lines = stream!!.bufferedReader().readLines().filter { it.isNotBlank() }.map { it.trim().split(" ") }
        val map = BallMap(TargetingConfig())
        val selector = Selector(map.cfg)
        var i = 0
        var frames = 0
        var aims = 0
        while (i < lines.size) {
            val f = lines[i++]
            assertEquals("F", f[0])
            val t = f[1].toDouble()
            val rx = f[2].toDouble()
            val ry = f[3].toDouble()
            val th = f[4].toDouble()
            selector.mode = ChaseMode.of(f[5])
            assertEquals(f[5], selector.mode.label)
            val tracks = (0 until f[6].toInt()).map {
                val k = lines[i++]
                assertEquals("K", k[0])
                TrackState(k[1].toInt(), k[2].toDouble(), k[3].toDouble(), k[4].toDouble(), k[5].toDouble(), color(k[6]))
            }
            val where = "frame $frames (t=$t)"
            val balls = map.update(
                t, tracks, { x, y -> inView(rx, ry, th, x, y) }, { x, y -> hypot(x - rx, y - ry) < 0.2 })
            val b = lines[i++]
            assertEquals("B", b[0])
            assertEquals("$where ball count", b.size - 1, balls.size)
            for ((j, ball) in balls.withIndex()) {
                val e = b[j + 1].split(":")
                assertEquals("$where ball id", e[0].toInt(), ball.id)
                assertEquals("$where ball ${ball.id} track", e[1].toInt(), ball.trackId ?: 0)
                assertEquals("$where ball ${ball.id} x", e[2].toDouble(), ball.x, tol)
                assertEquals("$where ball ${ball.id} y", e[3].toDouble(), ball.y, tol)
                assertEquals("$where ball ${ball.id} color", color(e[4]), ball.color)
            }
            val aim = selector.select(balls, rx, ry)
            val a = lines[i++]
            assertEquals("A", a[0])
            if (a[1] == "none") {
                assertNull("$where: expected no aim", aim)
            } else {
                assertNotNull("$where: expected an aim", aim)
                aim!!
                aims++
                assertEquals("$where aim kind", a[1], aim.kind)
                assertEquals("$where aim x", a[2].toDouble(), aim.x, tol)
                assertEquals("$where aim y", a[3].toDouble(), aim.y, tol)
                assertEquals("$where aim distance", a[4].toDouble(), aim.distance, tol)
                assertEquals("$where aim ball", a[5].toInt(), aim.ballId)
                assertEquals("$where aim count", a[6].toInt(), aim.count)
                assertEquals("$where aim color", color(a[7]), aim.color)
                assertEquals("$where aim members", a[8], aim.members.joinToString(","))
            }
            frames++
        }
        assertEquals(720, frames)
        assertEquals("the replay should aim at something most of the time", true, aims > 500)
    }
}
