package org.firstinspires.ftc.teamcode.pedro.procedures

import org.junit.Assert.*
import org.junit.Test
import kotlin.math.exp

class ForesightCalibrationTest {
    @Test fun responseUsesFinalFifteenSamplesAndTenToEightyPercentRise() {
        val times = List(20) { it * .05 }
        val speeds = times.mapIndexed { i, time -> if (i < 5) 20.0 * (1.0 - exp(-time / .2)) else 20.0 }
        val response = ForesightResponse.fit(times, speeds)
        assertEquals(.2, response.tau, 1e-10)
        assertEquals(.41616, response.kp(10.2), 1e-10)
        assertEquals(.15376, response.kp(6.2), 1e-10)
        assertEquals(.02, response.coast, 1e-10)
        assertEquals(.017, response.brake, 1e-10)
        assertThrows(IllegalArgumentException::class.java) { ForesightResponse.fit(times, List(20) { 0.0 }) }
        assertThrows(IllegalArgumentException::class.java) { ForesightResponse.fit(emptyList(), emptyList()) }
    }

    @Test fun speedUsesRollingWindowAndCoastingIgnoresRepeatedTimes() {
        val speed = ForesightSpeed()
        repeat(12) { speed.record(-it.toDouble()) }
        assertEquals(6.5, speed.average(), 0.0)
        val decel = ForesightDeceleration(10.0, 0L)
        assertFalse(decel.sample(0L, 8.0))
        assertTrue(decel.sample(500_000_000L, 0.0))
        assertEquals(16.0, decel.average(), 0.0)
    }

    @Test fun brakingUsesAxisLimitsAndWaitsBeforeReversing() {
        val f = ForesightTrials(ForesightAxis.FORWARD, 1.0)
        assertEquals(.7, f.update(0.0, 14.0, 0.0, 0.0, 10.0, 0.0)!!.forward(), 1e-12)
        assertEquals(-.001, f.update(1.0, 15.0, 0.0, 0.0, 10.0, 0.0)!!.forward(), 1e-12)
        assertNull(f.update(1.5, 18.0, 0.0, 0.0, .25, 0.0))
        assertNull(f.update(2.5, 18.0, 0.0, 0.0, .0, 0.0))
        assertNull(f.update(2.6, 18.0, 0.0, 0.0, .0, 0.0))
        assertTrue(f.update(2.7, 18.0, 0.0, 0.0, .0, 0.0)!!.forward() < 0)
        assertEquals(.001, f.update(2.8, 12.0, 0.0, 0.0, 8.0, 0.0)!!.forward(), 1e-12)
        val s = ForesightTrials(ForesightAxis.STRAFE, 36.0, ForesightBrake(.2, .05), 2.0)
        assertEquals(1.0, s.update(1.0, 0.0, 36.0, 0.0, 8.0, 0.0)!!.strafe(), 1e-12)
        val power = s.update(1.1, 0.0, 37.0, 0.0, 8.0, 1.0)!!
        assertEquals(-.15, power.turn(), 1e-12)
        assertEquals(-.151, power.strafe(), 1e-12)
    }

    @Test fun headingTrialUnwrapsCrossingsAndFitsTwelveStops() {
        val trials = ForesightTrials(ForesightAxis.HEADING)
        repeat(12) { i ->
            val direction = if (i % 2 == 0) 1.0 else -1.0
            val speed = 1.0 + .1 * i
            val time = 3.0 * i
            val distance = .1 * speed + .05 * speed * speed
            val start = direction * 3.1
            val end = start + direction * (distance - 2 * Math.PI)
            assertTrue(trials.update(time, 0.0, 0.0, start, 0.0, speed)!!.turn() * direction > 0.0)
            val brake = trials.update(time + 2.1, 0.0, 0.0, start, 0.0, speed)!!
            assertEquals(-.001 * direction, brake.turn(), 1e-12)
            assertNull(trials.update(time + 2.2, 0.0, 0.0, end, 0.0, 0.0))
        }
        assertTrue(trials.done)
        val fit = trials.fit()
        assertEquals(.1, fit.linear, 1e-9)
        assertEquals(.05, fit.quadratic, 1e-9)
    }
}
