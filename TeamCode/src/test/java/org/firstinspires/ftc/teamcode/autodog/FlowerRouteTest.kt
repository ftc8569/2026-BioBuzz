package org.firstinspires.ftc.teamcode.autodog

import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

class FlowerRouteTest {
    private val inch = FieldFrame.INCH
    private val size = 141.5 * inch
    private val flowers = FlowerZones.of(size, 0.0)
    private val tune = AutoDogTuning
    private fun route(blue: Boolean) = FlowerRoute(tune.autoFlowerClearanceM, tune.autoLimits(blue).robotArea, tune.autoHiveClearanceM)
    /** Meters on red's half; for blue the same spot turned half a turn. */
    private fun pose(x: Double, y: Double, blue: Boolean) =
        Pose((if (blue) size - x else x) / inch, (if (blue) size - y else y) / inch, 0.3)
    private fun closest(path: Path) = (0..500).minOf { i ->
        val p = path.curve.get(i / 500.0)
        flowers.minOf { hypot(p.x() * inch - it[0], p.y() * inch - it[1]) }
    }

    @Test
    fun `parking from below the side wall's FLOWER goes around it, inside the own half`() {
        for (blue in listOf(false, true)) {
            val from = pose(0.30, 0.60, blue)
            val park = pose(0.2877, 2.3921, blue)
            assertTrue("the straight line does hit", closest(com.pedropathing.api.Paths.line(from, park)) < 0.25)
            val path = route(blue).path(from, park)
            assertTrue("${closest(path)} m", closest(path) >= tune.autoFlowerClearanceM - 0.02)
            val area = tune.autoLimits(blue).robotArea
            for (i in 0..100) path.curve.get(i / 100.0).let { assertTrue(area.contains(it.x() * inch, it.y() * inch)) }
            assertEquals(from.x(), path.get(0.0).x(), 1e-6)
            assertEquals(park.y(), path.endPose().y(), 1e-6)
            assertEquals(park.heading(), path.endPose().heading(), 1e-6)
        }
    }

    @Test
    fun `every way back to launch and on to parking from the chase area is clear`() {
        for (blue in listOf(false, true)) {
            val route = route(blue)
            val launch = pose(58.4934 * inch, 6.6 * inch, blue)
            val park = pose(0.2877, 2.3921, blue)
            for (xi in 0..6) for (yi in 0..16) {
                val from = pose(0.2 + 0.2 * xi, 0.2 + 0.2 * yi, blue)
                val f = closest(com.pedropathing.api.Paths.line(from, from.let { Pose(it.x() + 1e-3, it.y(), 0.0) }))
                for (to in listOf(launch, park)) {
                    if (from.distance(to) < 1.0) continue
                    val gap = closest(route.path(from, to))
                    assertTrue("blue=$blue from $from to $to: $gap", gap >= minOf(f, tune.autoFlowerClearanceM) - 0.03)
                }
            }
        }
    }

    /** From the robot's center to the nearer HIVE side frame: x 0.60 m off the middle, 1 m long. */
    private fun toHive(xM: Double, yM: Double) =
        hypot(kotlin.math.abs(xM - size / 2) - 0.60, maxOf(0.0, kotlin.math.abs(yM - size / 2) - 0.50))

    @Test
    fun `every way back to launch and on to parking also misses the HIVE's frames`() {
        var detours = 0
        for (blue in listOf(false, true)) {
            val launch = pose(58.4934 * inch, 6.6 * inch, blue)
            val park = pose(0.2877, 2.3921, blue)
            for (xi in 0..13) for (yi in 0..33) {
                val from = pose(0.17 + 0.1 * xi, 0.15 + 0.1 * yi, blue)
                val start = toHive(from.x() * inch, from.y() * inch)
                for (to in listOf(launch, park)) {
                    if (from.distance(to) < 1.0) continue
                    val path = route(blue).path(from, to)
                    fun gap(p: Path) = (0..300).minOf { i -> p.curve.get(i / 300.0).let { toHive(it.x() * inch, it.y() * inch) } }
                    if (gap(com.pedropathing.api.Paths.line(from, to)) < 0.05) detours++
                    assertTrue("blue=$blue from $from to $to: ${gap(path)}",
                        gap(path) >= minOf(start, tune.autoHiveClearanceM) - 0.03)
                }
            }
        }
        assertTrue("some straight ways do hit a frame", detours > 10)
    }

    @Test
    fun `a ball behind the HIVE's frame is blocked, one beside it is not`() {
        val r = route(false)
        assertFalse(r.clearToBall(0.7, 1.8, 1.45, 1.8, 0.22))
        assertTrue(r.clearToBall(0.7, 1.8, 0.9, 1.0, 0.22))
        assertTrue(r.clearToBall(1.4, 0.3, 1.4, 0.9, 0.22))
        assertTrue("0 turns it off", FlowerRoute(0.4).clearToBall(0.7, 1.8, 1.45, 1.8, 0.22))
    }

    @Test
    fun `an open way stays a straight line`() {
        val from = pose(1.4, 0.3, false)
        val to = pose(0.6, 1.5, false)
        assertEquals(from.distance(to), route(false).path(from, to).curve.length(), 1e-6)
    }

    @Test
    fun `a ball behind a FLOWER is blocked, one in the open is not, and a robot at a FLOWER may leave it`() {
        val r = route(false)
        assertFalse(r.clearToBall(0.30, 0.60, 0.30, 1.90, 0.22))
        assertTrue(r.clearToBall(0.75, 0.60, 0.75, 1.90, 0.22))
        assertTrue(r.clearToBall(0.30, 1.0, 1.0, 0.8, 0.22))
        assertFalse(r.clearToBall(0.30, 1.0, 0.25, 1.6, 0.22))
        assertTrue("0 turns it off", FlowerRoute(0.0).clearToBall(0.30, 0.60, 0.30, 1.90, 0.22))
    }

    @Test
    fun `the robot stops short of the center line but can start where the autos start`() {
        for (blue in listOf(false, true)) {
            val area = tune.autoLimits(blue).robotArea
            fun at(x: Double) = area.contains(if (blue) size - x else x, 1.0)
            assertTrue(at(58.4934 * inch))
            assertTrue(at(size / 2 - 0.29))
            assertFalse(at(size / 2 - 0.27))
        }
    }
}
