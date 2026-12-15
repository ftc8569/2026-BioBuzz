package org.firstinspires.ftc.teamcode.teleop.vision

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.math.Twist
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*

class PedroHiveHeadingLockTest {
    @Test fun headingLockRetainsTranslationTurnsCorrectlyAndCapsBothSigns() {
        val follower=mock(Follower::class.java)
        `when`(follower.pose()).thenReturn(Pose(0.0,0.0,0.0))
        `when`(follower.twist()).thenReturn(Twist(0.0,0.0,0.0))
        val lock=PedroHiveHeadingLock(follower)
        val left=lock.calculate(.6,.2,1.0)
        assertEquals(.6,left.forward(),1e-9)
        assertEquals(-.2,left.strafe(),1e-9)
        assertEquals(.35,left.turn(),1e-9)
        assertEquals(-.35,lock.calculate(.6,.2,-1.0).turn(),1e-9)
        assertEquals(0.0,lock.calculate(.6,.2,.01).turn(),1e-9)
        verify(follower,never()).update()
        verify(follower,never()).hold(any(Pose::class.java))
    }
}
