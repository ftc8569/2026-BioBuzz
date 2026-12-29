package org.firstinspires.ftc.teamcode.sim

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.firstinspires.ftc.teamcode.autos.CenteredAutoShots
import org.junit.ClassRule
import org.junit.BeforeClass
import org.junit.Test

/** The stress machinery, quickly. The stress run itself is [SimStressRunner]. */
class SimStressTest {
    companion object {
        @ClassRule @JvmField val centeredTurret = CenteredAutoShots()
        @BeforeClass @JvmStatic fun loadOpenCv() = nu.pattern.OpenCV.loadLocally()
    }

    private fun assertPair(lo: Double, hi: Double, p: Pair<Double, Double>) {
        assertEquals(lo, p.first, 0.0005); assertEquals(hi, p.second, 0.0005)
    }

    @Test fun `wilson interval matches the published table`() {
        assertPair(0.4902, 0.9433, StressStats.wilson(8, 10))
        assertPair(0.0, 0.2775, StressStats.wilson(0, 10))
        assertPair(0.7225, 1.0, StressStats.wilson(10, 10))
        assertPair(0.0, 1.0, StressStats.wilson(0, 0))
        // 100 of 200: 0.5 +- 1.96 * 0.5 / sqrt(200 + 3.84)
        assertPair(0.4309, 0.5691, StressStats.wilson(100, 200))
    }

    @Test fun `thirds and spread of a range`() {
        val u = doubleArrayOf(0.1, 0.2, 0.5, 0.5, 0.9, 0.95)
        val y = doubleArrayOf(1.0, 1.0, 0.0, 1.0, 0.0, 0.0)
        val t = StressStats.thirds(u, y)
        assertEquals(listOf(1.0, 0.5, 0.0), t.toList())
        assertEquals(1.0, StressStats.spread(t), 1e-12)
        // u = 1.0 belongs to the top third, and an empty third is not a number.
        val edge = StressStats.thirds(doubleArrayOf(0.0, 1.0), doubleArrayOf(2.0, 4.0))
        assertEquals(2.0, edge[0], 0.0); assertTrue(edge[1].isNaN()); assertEquals(4.0, edge[2], 0.0)
        assertEquals(2.0, StressStats.spread(edge), 0.0)
        assertEquals(0.0, StressStats.spread(doubleArrayOf(Double.NaN, 3.0)), 0.0)
    }

    @Test fun `noise is zero when nothing varies and grows when outcomes are mixed`() {
        val u = DoubleArray(60) { (it + 0.5) / 60 }
        assertEquals(0.0, StressStats.noise(u, DoubleArray(60) { 1.0 }, 1), 0.0)
        val mixed = DoubleArray(60) { if (it % 2 == 0) 1.0 else 0.0 }
        val noise = StressStats.noise(u, mixed, 1)
        assertTrue("noise $noise", noise in 0.1..0.5)
        assertEquals(noise, StressStats.noise(u, mixed, 1), 0.0)
        // An outcome that follows the parameter exactly is far above that noise.
        assertTrue(StressStats.spread(StressStats.thirds(u, DoubleArray(60) { if (it < 30) 0.0 else 1.0 })) > 2 * noise)
    }

    @Test fun `the unknowns are drawn from their ranges and the same seed gives the same numbers`() {
        assertEquals(StressTable.draw(7).toList(), StressTable.draw(7).toList())
        assertEquals(StressTable.seed(1228, 5), StressTable.seed(1228, 5))
        assertTrue(StressTable.seed(1228, 5) != StressTable.seed(1228, 6))
        for (k in StressTable.unknowns) {
            assertEquals(k.low, k.value(0.0), 1e-9); assertEquals(k.high, k.value(1.0), 1e-9)
            assertTrue("${k.id} nominal ${k.nominal} is in its range", k.nominal in k.low..k.high)
            assertTrue("${k.id} has a reason", k.why.endsWith("."))
        }
        // Log scale: the middle of 0.06 to 1.5 is the geometric mean.
        assertEquals(Math.sqrt(0.06 * 1.5), StressTable.unknowns.first { it.id == "spinUp" }.value(0.5), 1e-9)
        val b = StressTable.build(StressTable.nominal, 3)
        assertEquals(SimParams().copy(seed = 3, loopStallEvery = 2.0), b.params)
    }

    private val pair = StressAutos.red.first { it.id == "BackupAutoRedLeft" }

    @Test fun `a run depends on its seed and not on what ran before`() {
        val dog = StressAutos.red.first { it.id == "RedPreloadParkFar" }
        val first = StressRun.random(pair, 99, 4)
        val other = StressRun.random(dog, 99, 2)
        val again = StressRun.random(pair, 99, 4)
        val sameAgain = StressRun.random(dog, 99, 2)
        assertEquals(StressCsv.row(first), StressCsv.row(again))
        assertEquals(StressCsv.row(other), StressCsv.row(sameAgain))
        assertFalse(StressCsv.row(first) == StressCsv.row(StressRun.random(pair, 99, 5)))
    }

    @Test fun `every auto runs twice and reports its outcome`() {
        for (auto in StressAutos.red) for (i in 0..1) {
            val r = StressRun.random(auto, 5, i)
            assertEquals("${auto.id} run $i: ${r.error}", "", r.error)
            assertEquals(StressTable.unknowns.size, r.values.size)
            assertEquals(auto.fires == null, r.fired == null)
            assertTrue("${auto.id} stays in 30 s", r.finished || r.finishedAt.isNaN())
            auto.fires?.let { assertEquals(r.shots >= it, r.fired) }
        }
    }

    @Test fun `collection clears the corner under slower braking and loop stalls`() {
        val red = StressAutos.red.first { it.id == "BioBuzzRed1_5" }
        // These placements used to reach the pickup wall at 34 and 40 in/s.
        for (auto in listOf(red, StressAutos.blueTwins.getValue(red.id))) {
            for (index in listOf(3, 114)) {
                val run = StressRun.random(auto, 1228, index)
                assertTrue("${auto.id} run $index: ${run.error}", run.finished && run.parked)
                assertEquals(0.0, run.obstacleHit, 0.0)
                assertEquals(0.0, run.wallHit, 0.0)
                if (index == 114) {
                    assertEquals(2, run.pickups)
                    assertTrue(run.ok)
                }
            }
        }
    }

    @Test fun `the blue twin of a red auto is the same run turned half way round`() {
        val red = StressAutos.red.first { it.id == "RedPreloadParkFar" }
        val twin = StressAutos.blueTwins.getValue(red.id)
        for (i in 0..1) {
            val a = StressRun.random(red, 5, i); val b = StressRun.random(twin, 5, i)
            assertEquals(a.ok, b.ok); assertEquals(a.tips > 0, b.tips > 0); assertEquals(a.shots, b.shots); assertEquals(a.parked, b.parked)
        }
    }

    private fun fake(auto: StressAuto, i: Int, tip: Boolean) = StressTable.draw(i.toLong()).let { u ->
        StressResult(auto.id, "random $i", i.toLong(), u, StressTable.values(u), true, 12.0, 4, true, 2, if (tip) 1 else 0,
            u[3] > 0.2, true, true, true, 1.0, 0.0, 0, "")
    }

    @Test fun `the summary has the shape the page reads`() {
        val auto = StressAutos.red[0]
        val n = 30
        val random = (0 until n).map { fake(auto, it, it % 3 == 0) }
        val oat = Array(StressTable.unknowns.size) { k -> Array(2) { fake(auto, 100 + k * 2 + it, k % 2 == 0) } }
        val one = StressReport.auto(auto, 1, random, oat, fake(auto, 999, false))
        val summary = StressReport.summary("2026-12-28", n, 1, listOf(one), emptyList(), 5)
        for (key in listOf("version", "date", "runs", "seed", "unknowns", "autos", "blue", "assumptions")) assertNotNull(key, summary[key])
        val unknowns = summary["unknowns"] as List<*>
        assertEquals(StressTable.unknowns.size, unknowns.size)
        val first = one
        for (key in listOf("id", "title", "alliance", "rates", "points", "nominal", "imp")) assertTrue(key, key in first)
        @Suppress("UNCHECKED_CAST") val rates = first["rates"] as Map<String, List<*>>
        assertEquals(listOf("finished", "fired", "tipped", "parked", "clean", "ok"), rates.keys.toList())
        assertEquals(n, rates.getValue("finished")[1])
        @Suppress("UNCHECKED_CAST") val imp = first["imp"] as Map<String, Map<String, Any?>>
        for (metric in listOf("ok", "tip")) {
            val rows = imp.getValue(metric)["rows"] as List<*>
            assertEquals(StressTable.unknowns.size, rows.size)
            assertTrue((rows[0] as List<*>).size == 5)
            assertNotNull(imp.getValue(metric)["noise"])
        }
        val json = SimTrace.json(summary)
        assertTrue("small enough: ${json.length}", json.length < 60_000)
        assertFalse(json.contains("NaN")); assertFalse(json.contains("<"))
        assertEquals(json.count { it == '{' }, json.count { it == '}' })
        assertEquals(json.count { it == '[' }, json.count { it == ']' })
    }

    @Test fun `the table of ranges in the csv has one column per unknown`() {
        val r = fake(StressAutos.red[0], 1, false)
        assertEquals(StressCsv.header().split(',').size, StressCsv.row(r).split(',').size)
    }
}
