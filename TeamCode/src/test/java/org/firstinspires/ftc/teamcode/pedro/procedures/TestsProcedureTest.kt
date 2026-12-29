package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.Gamepad
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class TestsProcedureTest {
    @Test fun `line curve and interpolation alternate the fixed 48 inch paths`() {
        for (mode in listOf(Tests.Test.LINE, Tests.Test.CURVED, Tests.Test.INTERPOLATION_CURVED)) {
            val paths = CheckPaths(mode)
            val outward = checkNotNull(paths.next(false))
            assertEquals(48.0, outward.endPose().x(), 1e-9)
            assertEquals(if (mode == Tests.Test.LINE) 0.0 else 48.0, outward.endPose().y(), 1e-9)
            assertNull(paths.next(false))
            val back = checkNotNull(paths.next(true))
            assertEquals(0.0, back.endPose().x(), 1e-9)
            assertEquals(0.0, back.endPose().y(), 1e-9)
            if (mode == Tests.Test.INTERPOLATION_CURVED) {
                assertEquals(PI, outward.heading(0.75), 1e-9)
                assertTrue(back.heading(0.25) != 0.0)
                assertEquals(0.0, back.heading(0.75), 1e-9)
            }
            assertSame(outward, paths.next(true))
        }
    }

    @Test fun `manual checks preserve Pedro stick directions`() {
        val pad = Gamepad().apply {
            left_stick_y = -0.5f
            left_stick_x = 0.75f
            right_stick_x = 0.25f
        }
        val powers = checkDrive(pad)
        assertEquals(0.5, powers.forward(), 0.0)
        assertEquals(-0.75, powers.strafe(), 0.0)
        assertEquals(-0.25, powers.turn(), 0.0)
    }

    @Test fun `odometry holds each axis through its transition and unwraps the turn across zero`() {
        val check = OdometryCheck()
        val p = Pose(10.0, 5.0, 6.1)
        assertEquals(OdometryCheck.Phase.FORWARD, check.step(1.0, p))
        assertEquals(OdometryCheck.Phase.FORWARD, check.step(1.1, p))
        assertEquals(OdometryCheck.Phase.LEFT, check.step(2.2, p))
        val q = Pose(10.0, 5.0, 0.3)
        assertEquals(OdometryCheck.Phase.TURN, check.step(3.3, q))
        assertFalse(check.passed)
        assertEquals(OdometryCheck.Phase.IDLE, check.step(3.4, q))
        assertEquals(AxisCheck.GOOD, check.heading)
        assertTrue(check.passed)
        check.step(3.5, Pose.zero())
        assertEquals(AxisCheck.TOO_HIGH, check.x)
        assertTrue(check.passed)
    }

    @Test fun `pod calibration bounds include both endpoints`() {
        fun check(x: Double) = AxisCheck.classify(x, 2.0, 144.0)
        assertEquals(AxisCheck.FLIPPED, check(-0.1))
        assertEquals(AxisCheck.TOO_HIGH, check(1.99))
        assertEquals(AxisCheck.GOOD, check(2.0))
        assertEquals(AxisCheck.GOOD, check(144.0))
        assertEquals(AxisCheck.TOO_LOW, check(144.01))
    }
}
