package org.firstinspires.ftc.teamcode.Subsytem

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.junit.Test
import org.mockito.Mockito.*

class RobotLocationSubsystemTest {
    @Test fun `location reader uses Pedro calibration and converts inches to millimeters`() {
        val config = Constants.localizerConfig
        val oldX = config.xPodOffset.get()
        val oldY = config.yPodOffset.get()
        val oldUnits = config.offsetUnits.get()
        val pinpoint = mock(GoBildaPinpointDriver::class.java)
        val map = mock(HardwareMap::class.java)
        `when`(map.get(GoBildaPinpointDriver::class.java, "pinpoint")).thenReturn(pinpoint)
        try {
            config.xPodOffset.set(2.0)
            config.yPodOffset.set(-3.0)
            config.offsetUnits.set(DistanceUnit.INCH)
            RobotLocationSubsystem(map)
            verify(pinpoint).setOffsets(50.8, -76.19999999999999, DistanceUnit.MM)
            verify(pinpoint).setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get())
            verify(pinpoint).setEncoderResolution(config.podType.get())
        } finally {
            config.xPodOffset.set(oldX)
            config.yPodOffset.set(oldY)
            config.offsetUnits.set(oldUnits)
        }
    }
    @Test fun `legacy reader normalizes rotation and writes raw heading on reset`() {
        val pinpoint=mock(GoBildaPinpointDriver::class.java)
        val map=mock(HardwareMap::class.java)
        `when`(map.get(GoBildaPinpointDriver::class.java,"pinpoint")).thenReturn(pinpoint)
        val unit=org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS
        `when`(pinpoint.position).thenReturn(org.firstinspires.ftc.robotcore.external.navigation.Pose2D(DistanceUnit.INCH,2.0,3.0,unit,-.4))
        val reader=RobotLocationSubsystem(map)
        org.junit.Assert.assertEquals(.4,reader.getLocation().headingRadians,1e-9)
        reader.setStartingLocation(FieldLocation(5.0,6.0,.7))
        val position=org.mockito.ArgumentCaptor.forClass(org.firstinspires.ftc.robotcore.external.navigation.Pose2D::class.java)
        verify(pinpoint).setPosition(position.capture())
        org.junit.Assert.assertEquals(-.7,position.value.getHeading(unit),1e-9)
        org.junit.Assert.assertEquals(5.0,position.value.getX(DistanceUnit.INCH),1e-9)
    }

}
