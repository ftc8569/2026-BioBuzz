package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.api.Paths
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.autodog.HiveFrame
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

    // ---- A blocked drive

    private class Clock { var now = 0L; fun at(s: Double) { now = (s * 1e9).toLong() } }

    private fun driving(clock: Clock, from: Pose, busy: Boolean = true): DriveToPoseCommand {
        `when`(follower.pose()).thenReturn(from)
        `when`(follower.isBusy).thenReturn(busy)
        val command = DriveToPoseCommand(follower, park, nanoTime = { clock.now })
        command.start()
        return command
    }

    @Test fun `a drive that makes no progress for 2 s is done, blocked, and stops the follower`() {
        val clock = Clock()
        val command = driving(clock, Pose(40.0, 43.0, 0.0))
        var t = 0.0
        while (!command.isDone && t < 10.0) {
            t += 0.05
            clock.at(t)
            command.update()
        }
        assertTrue(command.isDone)
        assertTrue(command.blocked)
        assertEquals(2.0, t, 0.11)
        command.stop(interrupted = false)
        verify(follower).stop()
    }

    @Test fun `a robot that keeps moving is not blocked`() {
        val clock = Clock()
        val command = driving(clock, Pose(40.0, 30.0, 0.0))
        for (i in 1..400) {
            clock.at(i * 0.05)
            `when`(follower.pose()).thenReturn(Pose(40.0, 30.0 + i * 0.1, 0.0))
            command.update()
        }
        assertFalse(command.isDone)
        assertFalse(command.blocked)
    }

    @Test fun `settling within 3 in of the target is not blocked`() {
        val clock = Clock()
        val command = driving(clock, Pose(park.x(), park.y() - 2.0, park.heading()))
        for (i in 1..400) {
            clock.at(i * 0.05)
            command.update()
        }
        assertFalse(command.isDone)
        assertFalse(command.blocked)
    }

    @Test fun `once the follower is not busy the drive is done, not blocked`() {
        val clock = Clock()
        val command = driving(clock, Pose(40.0, 43.0, 0.0))
        `when`(follower.isBusy).thenReturn(false)
        for (i in 1..100) {
            clock.at(i * 0.05)
            command.update()
        }
        assertTrue(command.isDone)
        assertFalse(command.blocked)
        command.stop(interrupted = false)
        verify(follower, never()).stop()
    }

    @Test fun `a robot already there does not wait for a stall`() {
        val clock = Clock()
        val command = driving(clock, Pose(11.5, 94.0, 0.0))
        assertTrue(command.isDone)
        clock.at(5.0)
        command.update()
        assertFalse(command.blocked)
    }

    // ---- Around the HIVE frame

    private val clearance = 10.0
    private fun lineBlocked(a: Pose, b: Pose) =
        HiveFrame.blocked(HiveFrame.bars(141.5), a.x(), a.y(), b.x(), b.y(), clearance)

    @Test fun `a free line is the same straight path as before`() {
        val from = Pose(60.0, 20.0, 0.0)
        val to = Pose(11.0, 30.0, Math.toRadians(90.0))
        assertFalse(lineBlocked(from, to))
        val path = pathAroundFrame(from, to, clearance, 141.5)
        assertEquals(Paths.line(from, to).linear(from, to).getSegments().size, path.getSegments().size)
        assertEquals(to.x(), path.endPose().x(), 1e-6)
        assertEquals(from.x(), path.get(0.0).x(), 1e-6)
    }

    @Test fun `a line that meets a bar is a path through waypoints that keep clear and end at the target`() {
        val from = Pose(70.0, 60.0, Math.toRadians(30.0))
        val target = Pose(125.0, 70.0, Math.toRadians(-90.0))
        assertTrue(lineBlocked(from, target))
        val path = pathAroundFrame(from, target, clearance, 141.5)
        assertTrue(path.getSegments().size >= 2)
        assertEquals(target.x(), path.endPose().x(), 1e-6)
        assertEquals(target.y(), path.endPose().y(), 1e-6)
        assertEquals(target.heading(), path.endPose().heading(), 1e-6)
        assertEquals(from.x(), path.get(0.0).x(), 1e-6)
        assertEquals(from.heading(), path.get(0.0).heading(), 1e-6)
        assertEquals(target.x(), path.get(1.0).x(), 1e-6)
        var previous = path.get(0.0)
        for (i in 1..200) {
            val at = path.get(i / 200.0)
            assertFalse("leg to ${at.x()}, ${at.y()}", HiveFrame.blocked(HiveFrame.bars(141.5), previous.x(), previous.y(), at.x(), at.y(), clearance - 0.5))
            previous = at
        }
    }
}
