package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.math.Pose
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.pedropathing.tuning.autotune.Display.FourWheelBot.Wheel
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.junit.Assert.*
import org.junit.Test
import java.util.OptionalDouble

class HardwareTunersTest {
    @Test fun `diagram and generated configuration agree on the wheel order`() {
        assertEquals(listOf(Wheel.FRONT_LEFT, Wheel.FRONT_RIGHT, Wheel.BACK_LEFT, Wheel.BACK_RIGHT),
            WheelPosition.entries.map { it.wheel })
        val code = mecanumConfigCode(listOf("driveFL", "driveFR", "driveBL", "driveBR"),
            listOf(Direction.REVERSE, Direction.FORWARD, Direction.REVERSE, Direction.FORWARD))
        assertTrue(code.contains("c.frontLeftName.set(\"driveFL\");"))
        assertTrue(code.contains("c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);"))
        assertTrue(code.contains("c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);"))
        assertEquals("\"left\\\"back\"", javaHardwareName("left\"back"))
    }

    @Test fun `pod displacements preserve direction and a reset final pose keeps the preceding sample`() {
        val previous = Pose(3.0, -5.0, 0.0)
        assertEquals(10.0, podScalar(-480.0, 48.0), 0.0)
        assertEquals(3.0, PinpointDirection.Axis.FORWARD.displacement(previous), 0.0)
        assertEquals(-5.0, PinpointDirection.Axis.STRAFE.displacement(previous), 0.0)
        assertEquals(listOf(2.5, -1.5), podOffsets(previous, Pose.zero()))
        assertEquals(listOf(-2.0, -0.0), podOffsets(previous, Pose(0.0, 4.0, 0.0)))
    }

    @Test fun `custom pod setup and exported offsets retain units and directions`() {
        val custom = PinpointSettings("pinpoint", PinpointTuner.PodType.CUSTOM, OptionalDouble.of(10.0), true, false)
        val config = custom.config(measureOffsets = true)
        assertEquals(EncoderDirection.REVERSED, config.xPodDirection.get())
        assertEquals(EncoderDirection.FORWARD, config.yPodDirection.get())
        assertEquals(DistanceUnit.INCH, config.encoderResolutionUnit.get())
        assertEquals(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU, config.resetMode.get())
        val offsets = listOf(2.5, -1.5)
        val code = custom.code(offsets)
        assertTrue(code.contains("OptionalDouble.of(10.0)"))
        assertTrue(code.contains("c.xPodOffset.set(2.5);"))
        assertFalse(code.contains("podType.set"))
        val preset = PinpointSettings("pinpoint", PinpointTuner.PodType.SWING_ARM, OptionalDouble.empty())
        assertTrue(preset.code(offsets).contains("goBILDA_SWINGARM_POD"))
    }
}
