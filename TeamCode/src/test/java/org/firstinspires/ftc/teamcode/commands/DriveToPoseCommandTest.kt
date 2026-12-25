package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.mockito.ArgumentCaptor
import org.mockito.ArgumentMatchers.any
import org.mockito.Mockito.mock
import org.mockito.Mockito.never
import org.mockito.Mockito.verify
import org.mockito.Mockito.`when`

class DriveToPoseCommandTest {
    private val follower: Follower = mock(Follower::class.java)
    private val park = Pose(11.3267, 94.1791, Math.toRadians(90.0))

    @Test fun `the path starts where the robot is when the command starts, not where it was built`() {
        `when`(follower.pose()).thenReturn(Pose(58.0, 7.0, 0.0))
        val command = DriveToPoseCommand(follower, park)
        assertFalse("not done before it has started", command.isDone)
        // The chase has moved the robot since.
        `when`(follower.pose()).thenReturn(Pose(40.0, 30.0, Math.toRadians(45.0)))
        `when`(follower.isBusy).thenReturn(true)
        command.start()
        val followed = ArgumentCaptor.forClass(Path::class.java)
        verify(follower).follow(followed.capture())
        val path = followed.value
        assertEquals(40.0, path.get(0.0).x(), 1e-6)
        assertEquals(30.0, path.get(0.0).y(), 1e-6)
        assertEquals(Math.toRadians(45.0), path.get(0.0).heading(), 1e-6)
        assertEquals(park.x(), path.endPose().x(), 1e-6)
        assertEquals(park.y(), path.endPose().y(), 1e-6)
        assertEquals(park.heading(), path.endPose().heading(), 1e-6)
        assertFalse(command.isDone)
        `when`(follower.isBusy).thenReturn(false)
        assertTrue(command.isDone)
        command.stop(interrupted = false)
        verify(follower, never()).stop()
        assertEquals(setOf<Any>(follower), command.requirements)
    }

    @Test fun `a robot that is already there follows nothing`() {
        `when`(follower.pose()).thenReturn(Pose(11.5, 94.0, 0.0))
        `when`(follower.isBusy).thenReturn(true)
        val command = DriveToPoseCommand(follower, park)
        command.start()
        verify(follower, never()).follow(any())
        assertNull(command.path)
        assertTrue(command.isDone)
    }

    @Test fun `an interrupted drive stops the follower`() {
        `when`(follower.pose()).thenReturn(Pose(40.0, 30.0, 0.0))
        val command = DriveToPoseCommand(follower, park)
        command.start()
        command.stop(interrupted = true)
        verify(follower).stop()
    }
}
