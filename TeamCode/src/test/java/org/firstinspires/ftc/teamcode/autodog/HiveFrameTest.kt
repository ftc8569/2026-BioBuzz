package org.firstinspires.ftc.teamcode.autodog

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** The HIVE frame's geometry, the straight-line check, and the way around. Inches, 141.5 in FIELD, unless said. */
class HiveFrameTest {
    private val field = 141.5
    private val bars = HiveFrame.bars(field)
    private val half = 9.0

    @Test fun `the bars stand at the manual's width and depth, measured from the middle`() {
        assertEquals(70.75 - 24.73, bars[0][0], 1e-9)
        assertEquals(70.75 - 24.73 + 2.0, bars[0][1], 1e-9)
        assertEquals(70.75 + 24.73, bars[1][1], 1e-9)
        assertEquals(70.75 - 19.475, bars[0][2], 1e-9)
        assertEquals(70.75 + 19.475, bars[1][3], 1e-9)
        // A FIELD of 144 in puts the same bars 1.25 in further out along each axis.
        assertEquals(bars[0][0] + 1.25, HiveFrame.bars(144.0)[0][0], 1e-9)
        // In meters it is the same frame.
        assertEquals(bars[0][0] * 0.0254, HiveFrame.bars(field * 0.0254, 0.0254)[0][0], 1e-9)
    }

    @Test fun `a straight drive across a bar is blocked`() {
        assertTrue(HiveFrame.blocked(bars, 30.0, 70.0, 60.0, 70.0, half))
        assertTrue(HiveFrame.blocked(bars, 100.0, 60.0, 40.0, 80.0, half))
    }

    @Test fun `a drive along y between the bars, or past their ends, is free`() {
        assertFalse(HiveFrame.blocked(bars, 70.75, 20.0, 70.75, 120.0, half))
        assertFalse(HiveFrame.blocked(bars, 30.0, 20.0, 110.0, 20.0, half))
        assertFalse(HiveFrame.blocked(bars, 30.0, 110.0, 110.0, 110.0, half))
        assertFalse(HiveFrame.blocked(bars, 20.0, 20.0, 20.0, 120.0, half))
    }

    @Test fun `the robot's half width counts, a pass closer than it is blocked`() {
        // The bar's outer face is at x = 46.02: a line at 44 in leaves 2 in, one at 30 in leaves 16.
        assertTrue(HiveFrame.blocked(bars, 44.0, 20.0, 44.0, 120.0, half))
        assertFalse(HiveFrame.blocked(bars, 44.0, 20.0, 44.0, 120.0, 0.5))
        assertFalse(HiveFrame.blocked(bars, 30.0, 20.0, 30.0, 120.0, half))
    }

    @Test fun `a robot against a bar may drive away or along it, not further in`() {
        // Touching the bar's outer face (its center one half width from it).
        val x = 46.02 - half
        assertFalse(HiveFrame.blocked(bars, x, 70.0, x - 20.0, 70.0, half))
        assertFalse(HiveFrame.blocked(bars, x, 70.0, x, 120.0, half))
        assertTrue(HiveFrame.blocked(bars, x, 70.0, x + 10.0, 70.0, half))
    }

    @Test fun `a free line needs no waypoint`() {
        assertTrue(HiveFrame.detour(bars, 30.0, 20.0, 110.0, 20.0, half).isEmpty())
    }

    @Test fun `around a bar takes one waypoint, and the legs are free`() {
        val way = HiveFrame.detour(bars, 30.0, 70.0, 60.0, 70.0, half)
        // Over (or under) an end of the left bar: the way into the middle.
        assertTrue(way.size in 1..2)
        assertFree(30.0, 70.0, 60.0, 70.0, way)
    }

    @Test fun `from one side of the frame to the other takes at most two waypoints`() {
        val way = HiveFrame.detour(bars, 30.0, 70.0, 112.0, 70.0, half)
        assertTrue(way.size in 1..2)
        assertFree(30.0, 70.0, 112.0, 70.0, way)
    }

    @Test fun `from between the bars out to the side goes along them first`() {
        val way = HiveFrame.detour(bars, 70.75, 70.0, 20.0, 80.0, half)
        assertTrue(way.size in 1..2)
        assertFree(70.75, 70.0, 20.0, 80.0, way)
    }

    @Test fun `from against a bar, round it`() {
        val x = 46.02 - half
        val way = HiveFrame.detour(bars, x, 70.0, 80.0, 70.0, half)
        assertTrue(way.isNotEmpty())
        assertFree(x, 70.0, 80.0, 70.0, way)
    }

    @Test fun `the same holds for the other half of the FIELD`() {
        val way = HiveFrame.detour(bars, 112.0, 70.0, 80.0, 70.0, half)
        assertTrue(way.isNotEmpty())
        assertFree(112.0, 70.0, 80.0, 70.0, way)
    }

    private fun assertFree(x0: Double, y0: Double, x1: Double, y1: Double, way: List<DoubleArray>) {
        val points = listOf(doubleArrayOf(x0, y0)) + way + listOf(doubleArrayOf(x1, y1))
        for ((a, b) in points.zipWithNext()) {
            assertFalse("leg ${a.toList()} to ${b.toList()}", HiveFrame.blocked(bars, a[0], a[1], b[0], b[1], half))
        }
    }
}
