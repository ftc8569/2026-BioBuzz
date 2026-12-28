package org.firstinspires.ftc.teamcode.autodog

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

/** The target selector leaves a ball alone when a straight drive to it would meet a bar of the HIVE frame. */
class FrameTargetingTest {
    private val inch = FieldFrame.INCH
    private val size = 144 * inch
    private fun ball(id: Int, xIn: Double, yIn: Double) = MapBall(id, id, xIn * inch + 0.0, yIn * inch, 0.0, 0.0, 'Y', 0.0)
    private fun config(on: Boolean = true) = TargetingConfig(
        bars = if (on) HiveFrame.bars(size, inch) else emptyList(), barClearance = 0.26)
    private fun pick(cfg: TargetingConfig, balls: List<MapBall>, xIn: Double, yIn: Double) =
        Selector(cfg, ChaseMode.of("ball")).select(balls, xIn * inch, yIn * inch)

    // The frame's middle is at 72 in on a 144 in FIELD.
    private val behind = ball(1, 100.0, 72.0)   // across both bars from a robot at x = 30
    private val reachable = ball(2, 30.0, 143.0) // a little farther away, in the clear

    @Test fun `a ball across a bar is not the aim even when it is the nearest`() {
        assertEquals(1, pick(config(false), listOf(behind, reachable), 30.0, 72.0)!!.ballId)
        assertEquals(2, pick(config(), listOf(behind, reachable), 30.0, 72.0)!!.ballId)
    }

    @Test fun `with only a ball across a bar there is nothing to chase`() {
        assertNotNull(pick(config(false), listOf(behind), 30.0, 72.0))
        assertNull(pick(config(), listOf(behind), 30.0, 72.0))
    }

    @Test fun `a ball between the side frames is reached along y`() {
        val between = ball(3, 72.0, 80.0)
        assertEquals(3, pick(config(), listOf(between), 72.0, 20.0)!!.ballId)
        assertNull(pick(config(), listOf(between), 30.0, 72.0))
    }

    @Test fun `the same balls without the frame's data are chosen as before`() {
        val cfg = TargetingConfig()
        assertEquals(1, pick(cfg, listOf(behind, reachable), 70.0, 72.0)!!.ballId)
    }

    @Test fun `the tuning switch turns it off, and the bars are measured from the middle of the tracker's FIELD`() {
        val on = AutoDogTuning.targeting(size)
        assertEquals(2, on.bars.size)
        assertEquals(size / 2 - 24.73 * inch, on.bars[0][0], 1e-9)
        assertEquals(AutoDogTuning.robotHalfWidthM + AutoDogTuning.frameMarginM, on.barClearance, 1e-12)
        AutoDogTuning.avoidFrame = false
        try {
            assertEquals(0, AutoDogTuning.targeting(size).bars.size)
        } finally {
            AutoDogTuning.avoidFrame = true
        }
    }
}
