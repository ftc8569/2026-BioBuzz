package org.firstinspires.ftc.teamcode.autodog

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class DogFreshnessTest {
    private var frame: FrameBalls? = null
    private val dog = AutoDogPipeline(
        CameraIntrinsics.GLOBAL_SHUTTER_720P, CameraMount(), TrackerConfig.biobuzz(),
        TargetingConfig(), ChaseMode.BALL, { frame }, maxTargetAgeS = { 0.25 }
    )

    private fun capture(seq: Long, t: Double) {
        frame = FrameBalls(seq, t, true, 0.0, 1.0,
            listOf(PixelDetection(650.0, 390.0, 'Y')), emptyList())
    }

    private fun step(now: Double) = dog.update(now, 0.9, 1.0, 0.0)

    @Test fun `a placeable frame expires from capture even if processing just finished`() {
        step(1.0)
        repeat(5) { i ->
            val t = 1.125 + i / 32.0
            capture(1L + i, t)
            step(t + 0.125)
        }
        assertTrue(dog.visionFresh && dog.aim != null)
        assertNull(step(1.5))
        assertFalse(dog.visionFresh)
        capture(6, 1.375)
        assertNull(step(1.75))
        assertFalse(dog.visionFresh)
    }

    @Test fun `a malformed capture never reaches the tracker and a new frame recovers`() {
        step(1.0)
        val invalid = listOf(Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, 1.26)
        for ((i, t) in invalid.withIndex()) {
            capture(i + 1L, t)
            assertNull(step(1.25))
            assertFalse(dog.visionFresh || dog.tookFrame)
            assertNull(dog.lastFrame)
            assertTrue(dog.tracker.tracks.isEmpty())
        }
        // The rejected future frame cannot become usable just by waiting.
        step(1.5)
        assertFalse(dog.visionFresh)
        capture(5, 1.5)
        step(1.5)
        assertTrue(dog.visionFresh && dog.tookFrame && dog.fps.isFinite())
        capture(6, Double.NaN)
        assertNull(step(1.51))
        assertFalse(dog.visionFresh)
        assertEquals(5L, dog.lastFrame?.seq)
        capture(7, 1.52)
        step(1.52)
        assertTrue(dog.visionFresh && dog.fps > 0 && dog.fps.isFinite())
    }

    @Test fun `invalid host clocks cannot pollute pose history or authorize a chase`() {
        capture(1, 2.0)
        step(2.0)
        assertTrue(dog.visionFresh)
        for (now in listOf(1.9, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertNull(step(now))
            assertFalse(dog.visionFresh)
            assertEquals(1, dog.tracker.poses.size)
        }
        capture(2, 2.125)
        step(2.125)
        assertTrue(dog.visionFresh)
        assertEquals(2, dog.tracker.poses.size)
    }

    @Test fun `laptop target needs two fresh timestamps and finite predictions`() {
        val target = AutoDogTarget(1.0, true, 1, 2.0, 3.0, 1.0, -1.0, 'Y', 1.125)
        fun predict(t: AutoDogTarget) = t.chasePoint(1.125, 0.25)
        assertEquals(2.125 to 2.875, predict(target))
        assertNull(target.chasePoint(1.125, Double.POSITIVE_INFINITY))
        assertNull(predict(target.copy(hasTarget = false)))
        for (t in listOf(0.875, 1.126, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY)) {
            assertNull(predict(target.copy(receivedAt = t)))
            assertNull(predict(target.copy(tRc = t)))
        }
        assertNull(predict(target.copy(x = Double.NaN)))
        assertNull(predict(target.copy(vy = Double.POSITIVE_INFINITY)))
        assertNull(predict(target.copy(x = Double.MAX_VALUE, vx = Double.MAX_VALUE)))
    }
}
