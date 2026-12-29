package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import org.junit.Assert.*
import org.junit.Test
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*

class ShootCommandTest {
    private class Rig {
        val follower = mock(Follower::class.java)
        val shooter = mock(ShooterSubsystem::class.java)
        val intake = mock(IntakeSubsystem::class.java)
        var now = 0L
        var ready = false
        var aligned = true
        var power = 0.0
        val command = ShootCommand(follower, shooter, intake, nanoTime = { now }, aimReady = { aligned })
        init {
            `when`(follower.pose()).thenReturn(Pose(0.0, 0.0, 0.0))
            `when`(shooter.feedReady).thenAnswer { ready }
            `when`(shooter.blockerOpen).thenAnswer { ready }
            `when`(shooter.blockerOpenIssued).thenAnswer { ready }
            doAnswer { power = it.getArgument(0); null }.`when`(intake).setPower(anyDouble())
            doAnswer { power = 0.0; null }.`when`(intake).forceStop()
            command.start()
        }
        fun step(ms: Long) { now = ms * 1_000_000; command.update() }
    }

    @Test fun `waits for speed and blocker then transfers for exactly one second`() {
        val rig = Rig()
        verify(rig.follower).hold(rig.follower.pose())
        rig.step(5000)
        assertEquals(0.0, rig.power, 0.0)
        assertFalse(rig.command.isDone)
        verify(rig.shooter).updateShot(0.72, ControlMode.VELOCITY_LQR)
        rig.ready = true
        rig.step(6000)
        rig.step(6199)
        assertEquals(0.0, rig.power, 0.0)
        rig.step(6200)
        assertEquals(1.0, rig.power, 0.0)
        rig.step(7199)
        assertEquals(1.0, rig.power, 0.0)
        assertFalse(rig.command.isDone)
        rig.step(7200)
        assertTrue(rig.command.isDone)
        assertEquals(0.0, rig.power, 0.0)
        rig.command.stop(interrupted = false)
        assertEquals(0.0, rig.power, 0.0)
        verify(rig.shooter, times(2)).forceStop()
    }

    @Test fun `cancel stops transfer and command can be reused with fresh timers`() {
        val rig = Rig()
        rig.ready = true
        rig.step(0)
        rig.step(200)
        assertEquals(1.0, rig.power, 0.0)
        rig.command.stop(interrupted = true)
        assertEquals(0.0, rig.power, 0.0)
        verify(rig.shooter, times(2)).forceStop()
        rig.command.start()
        rig.step(200)
        assertEquals(0.0, rig.power, 0.0)
        assertFalse(rig.command.isDone)
        rig.step(400)
        assertEquals(1.0, rig.power, 0.0)
        assertFalse(rig.command.isDone)
    }

    @Test fun `a failed spin-up ends the command without transferring`() {
        val rig = Rig()
        rig.step(6999)
        assertFalse(rig.command.isDone)
        rig.step(7000)
        assertTrue(rig.command.isDone)
        verify(rig.intake, never()).setPower(1.0)
        assertEquals(0.0, rig.power, 0.0)
    }
    @Test fun `readiness loss stops transfer and restarts its timing after recovery`() {
        val rig = Rig()
        rig.ready = true
        rig.step(0)
        rig.step(200)
        rig.step(800)
        assertFalse(rig.command.isDone)
        rig.ready = false
        rig.step(900)
        assertEquals(0.0, rig.power, 0.0)
        rig.ready = true
        rig.step(1000)
        rig.step(1200)
        rig.step(2199)
        assertFalse(rig.command.isDone)
        rig.step(2200)
        assertTrue(rig.command.isDone)
    }

    @Test fun `turret alignment gates the blocker and requires a fresh delay after losing aim`() {
        val rig = Rig()
        rig.ready = true
        rig.step(0)
        rig.step(200)
        assertEquals(1.0, rig.power, 0.0)
        clearInvocations(rig.shooter)
        rig.aligned = false
        rig.step(500)
        assertEquals(0.0, rig.power, 0.0)
        verify(rig.shooter).permitBlocker(false)
        rig.aligned = true
        rig.step(600)
        rig.step(799)
        assertEquals(0.0, rig.power, 0.0)
        rig.step(800)
        assertEquals(1.0, rig.power, 0.0)
    }
}
