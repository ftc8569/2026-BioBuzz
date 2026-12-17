package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.autodog.Aim
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.ChaseArea
import org.firstinspires.ftc.teamcode.autodog.ChaseEnd
import org.firstinspires.ftc.teamcode.autodog.ChaseEyes
import org.firstinspires.ftc.teamcode.autodog.ChaseLimits
import org.firstinspires.ftc.teamcode.autodog.ChaseLook
import org.firstinspires.ftc.teamcode.autodog.MapBall
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.ArgumentMatchers.eq
import org.mockito.Mockito.clearInvocations
import org.mockito.Mockito.doThrow
import org.mockito.Mockito.inOrder
import org.mockito.Mockito.mock
import org.mockito.Mockito.never
import org.mockito.Mockito.verify
import org.mockito.Mockito.`when`

class ChaseBallsCommandTest {
    private class Rig(budgetS: Double = 8.0) {
        val follower: Follower = mock(Follower::class.java)
        val intake: IntakeSubsystem = mock(IntakeSubsystem::class.java)
        var now = 0L
        var x = 1.0
        var y = 1.0
        var theta = 0.0
        var aim: Aim? = null
        var balls: List<MapBall> = emptyList()
        var looks = 0
        val limits = ChaseLimits(ChaseArea.ownHalf(blue = false), budgetS = budgetS)
        val command = ChaseBallsCommand(follower, intake, ChaseEyes { looks++; ChaseLook(x, y, theta, aim, balls) },
            limits, { now })
        fun at(seconds: Double) { now = (seconds * 1e9).toLong() }
        fun aimAt(ax: Double, ay: Double) {
            aim = Aim(ax, ay, Math.hypot(ax - x, ay - y), "ball", 1, 1, 'Y', listOf(1))
        }
    }

    @Test fun `it holds the drivetrain and the intake as a path command does`() {
        val rig = Rig()
        assertEquals(setOf<Any>(rig.follower, rig.intake), rig.command.requirements)
        val path = FollowPathCommand(rig.follower, mock(Path::class.java), { true }, rig.intake)
        assertEquals(path.requirements, rig.command.requirements)
    }

    @Test fun `it takes the follower to manual, drives at the ball with the intake on, and only turns when the ball is to the side`() {
        val rig = Rig()
        rig.command.start()
        verify(rig.follower).manual(0.0, 0.0, 0.0)
        assertTrue(rig.command.active)
        // A ball 1 m straight ahead: forward at the cap, no turn.
        rig.aimAt(2.0, 1.0)
        rig.at(0.1)
        rig.command.update()
        verify(rig.follower).manual(eq(AutoDogTuning.maxForward), eq(0.0), eq(0.0))
        verify(rig.intake).setPower(AutoDogTuning.intakePower)
        // A ball 1 m to the left: turn counterclockwise at the cap and do not drive yet.
        rig.aimAt(1.0, 2.0)
        rig.at(0.2)
        rig.command.update()
        assertEquals(AutoDogTuning.maxTurn, rig.command.power.turn, 1e-9)
        assertEquals(0.0, rig.command.power.forward, 1e-9)
        verify(rig.follower).manual(eq(rig.command.power.forward), eq(0.0), eq(AutoDogTuning.maxTurn))
        verify(rig.follower, never()).follow(org.mockito.ArgumentMatchers.any())
        assertFalse(rig.command.isDone)
    }

    @Test fun `with nothing to chase it turns on the spot, then gives up and frees the follower`() {
        val rig = Rig()
        rig.command.start()
        rig.at(1.0)
        rig.command.update()
        verify(rig.follower).manual(0.0, 0.0, rig.limits.searchTurn)
        clearInvocations(rig.follower, rig.intake)
        rig.at(2.0)
        rig.command.update()
        assertTrue(rig.command.isDone)
        assertEquals(ChaseEnd.NOTHING_TO_CHASE, rig.command.why)
        assertFalse(rig.command.active)
        verify(rig.follower).stop()
        verify(rig.intake).forceStop()
        verify(rig.follower, never()).manual(anyDouble(), anyDouble(), anyDouble())
        // Further updates do nothing: the next command owns the follower now.
        clearInvocations(rig.follower, rig.intake)
        val looked = rig.looks
        rig.at(2.1)
        rig.command.update()
        assertEquals(looked, rig.looks)
        verify(rig.follower, never()).manual(anyDouble(), anyDouble(), anyDouble())
    }

    @Test fun `it stops at the end of its time even while a ball is in reach`() {
        val rig = Rig(budgetS = 3.0)
        rig.command.start()
        rig.aimAt(2.0, 1.0)
        rig.at(2.9)
        rig.command.update()
        assertFalse(rig.command.isDone)
        rig.at(3.0)
        rig.command.update()
        assertEquals(ChaseEnd.OUT_OF_TIME, rig.command.why)
        val order = inOrder(rig.follower, rig.intake)
        order.verify(rig.follower).stop()
        order.verify(rig.intake).forceStop()
    }

    @Test fun `it stops when the robot is outside its area`() {
        val rig = Rig()
        rig.command.start()
        rig.aimAt(1.4, 1.0)
        rig.x = rig.limits.area.xMax + 0.2
        rig.at(0.5)
        rig.command.update()
        assertEquals(ChaseEnd.LEFT_AREA, rig.command.why)
        verify(rig.follower).stop()
    }

    @Test fun `it stops when enough balls were collected, and reports the count`() {
        val rig = Rig()
        rig.command.start()
        for (i in 1..3) {
            rig.balls = listOf(MapBall(i, i, 1.25, 1.0, 0.0, 0.0, 'Y', 0.0))
            rig.aimAt(1.25, 1.0)
            rig.at(i * 1.0)
            rig.command.update()
            rig.balls = emptyList()
            rig.aim = null
            rig.at(i * 1.0 + 0.1)
            rig.command.update()
        }
        assertEquals(3, rig.command.collected)
        assertEquals(ChaseEnd.ENOUGH_BALLS, rig.command.why)
        assertTrue(rig.command.isDone)
    }

    @Test fun `with no time left it never drives`() {
        val rig = Rig(budgetS = 0.0)
        rig.command.start()
        assertTrue(rig.command.isDone)
        assertEquals(ChaseEnd.OUT_OF_TIME, rig.command.why)
        rig.command.update()
        verify(rig.follower, never()).manual(anyDouble(), anyDouble(), anyDouble())
        verify(rig.follower).stop()
        assertEquals(0, rig.looks)
    }

    @Test fun `an interrupted chase stops the intake even if the follower throws, and can be started again`() {
        val rig = Rig()
        rig.command.start()
        rig.aimAt(2.0, 1.0)
        rig.at(0.1)
        rig.command.update()
        doThrow(IllegalStateException("follower lost")).`when`(rig.follower).stop()
        val error = runCatching { rig.command.stop(interrupted = true) }.exceptionOrNull()
        assertNotNull(error)
        verify(rig.intake).forceStop()
        assertFalse(rig.command.active)
        // A fresh start has a fresh clock and a fresh count.
        org.mockito.Mockito.reset(rig.follower)
        `when`(rig.follower.pose()).thenReturn(Pose(0.0, 0.0, 0.0))
        rig.at(50.0)
        rig.command.start()
        rig.at(50.1)
        rig.command.update()
        assertFalse(rig.command.isDone)
        assertNull(runCatching { rig.command.stop(interrupted = false) }.exceptionOrNull())
    }
}
