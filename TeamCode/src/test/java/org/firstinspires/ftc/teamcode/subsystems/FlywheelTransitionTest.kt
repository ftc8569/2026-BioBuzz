package org.firstinspires.ftc.teamcode.subsystems

import org.junit.Assert.*
import org.junit.Test

class FlywheelTransitionTest {
    @Test fun `invalid model clears gain even at unchanged period and recovery uses fresh settings`() {
        val model = FlywheelLqrConfig(0.0024, 0.00015, 10.0, 3.0)
        val controller = FlywheelLqr()
        val first = controller.calculate(3000.0, 3240.0, 0.02, model)
        assertNotNull(first)
        assertTrue(controller.feedbackGain > 0.0)
        assertNull(controller.calculate(3000.0, 3240.0, 0.02, model.copy(kA = Double.NaN)))
        assertEquals(0.0, controller.feedbackGain, 0.0)
        val next = model.copy(kV = 0.0028)
        assertEquals(FlywheelLqr().calculate(3000.0, 3240.0, 0.02, next),
            controller.calculate(3000.0, 3240.0, 0.02, next))
    }

    @Test fun `trim integrates only remaining headroom and limits long intervals`() {
        val trim = FlywheelVoltageTrim()
        assertEquals(12.0, trim.apply(11.99, 100.0, 0.02, 12.0, 0.008), 0.0)
        assertEquals(0.01, trim.volts, 1e-12)
        assertEquals(10.05, trim.apply(10.0, 100.0, 1.0, 12.0, 0.008), 1e-12)
        assertEquals(0.0, trim.apply(0.0, -100.0, 1.0, 12.0, 1.0), 0.0)
        assertEquals(9.0, trim.apply(9.0, 0.0, 0.02, 12.0, Double.NaN), 0.0)
    }
}
