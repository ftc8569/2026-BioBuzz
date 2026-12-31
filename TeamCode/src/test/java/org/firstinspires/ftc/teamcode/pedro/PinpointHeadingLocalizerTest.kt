package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.algorithm.Algorithm
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.follower.Follower
import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*
import org.mockito.ArgumentCaptor

class PinpointHeadingLocalizerTest {
    @Test fun rejectsAnUnhealthySampleBeforePedroCommandsTheDrivetrain() {
        val sensor = mock(Localizer::class.java)
        val drivetrain = mock(Drivetrain::class.java)
        val algorithm = mock(Algorithm::class.java)
        val sampleCheck = mock(Runnable::class.java)
        val follower = Follower(PinpointHeadingLocalizer(sensor, sampleCheck), drivetrain, algorithm)
        follower.hold(Pose(0.0, 0.0, 0.0))
        val fault = IllegalStateException("Pinpoint status: FAULT_BAD_READ")
        doThrow(fault).`when`(sampleCheck).run()

        assertSame(fault, assertThrows(IllegalStateException::class.java) { follower.update() })
        inOrder(sensor, sampleCheck).apply {
            verify(sensor).update()
            verify(sampleCheck).run()
        }
        verify(sensor, times(1)).update()
        verifyNoInteractions(drivetrain, algorithm)
    }

    @Test fun sensorRightForwardMapsToForwardLeftAndPreservesCounterclockwiseYaw() {
        val sensor=mock(Localizer::class.java)
        `when`(sensor.state()).thenReturn(MotionState.ofVelocity(Pose(-8.0,4.0,.5),Velocity(-2.0,1.0,.1)))
        val localizer=PinpointHeadingLocalizer(sensor)
        localizer.update()
        val state=localizer.state()
        assertEquals(.5,state.pose().heading(),1e-9)
        assertEquals(.1,state.velocity().omega,1e-9)
        assertEquals(4.0,state.pose().x(),0.0)
        assertEquals(8.0,state.pose().y(),0.0)
        assertEquals(1.0,state.velocity().vx,0.0)
        assertEquals(2.0,state.velocity().vy,0.0)
        verify(sensor,times(1)).update()
    }

    @Test fun headingResetIsConvertedBackAtSensorBoundaryAndRoundTrips() {
        val sensor=mock(Localizer::class.java)
        val localizer=PinpointHeadingLocalizer(sensor)
        localizer.setPose(Pose(3.0,7.0,.6))
        val pose=ArgumentCaptor.forClass(Pose::class.java)
        verify(sensor).setPose(pose.capture())
        assertEquals(.6,kotlin.math.atan2(kotlin.math.sin(pose.value.heading()),kotlin.math.cos(pose.value.heading())),1e-9)
        assertEquals(-7.0,pose.value.x(),0.0)
        assertEquals(3.0,pose.value.y(),0.0)
        `when`(sensor.state()).thenReturn(MotionState.ofVelocity(pose.value,Velocity.zero()))
        assertEquals(.6,localizer.pose().heading(),1e-9)
        assertEquals(3.0, localizer.pose().x(), 0.0)
        assertEquals(7.0, localizer.pose().y(), 0.0)
    }
}
