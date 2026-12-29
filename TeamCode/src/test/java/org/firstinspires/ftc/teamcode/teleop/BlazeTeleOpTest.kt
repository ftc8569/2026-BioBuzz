package org.firstinspires.ftc.teamcode.teleop

import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog
import org.firstinspires.ftc.teamcode.hardware.BlazeSession
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*

class BlazeTeleOpTest {
    private val rig = TeleOpTestRig(runFrameworkLoop = true, useMatchDefault = true)
    private val stream = mock(BlazeSession::class.java)

    init {
        doReturn(stream).`when`(rig.op).createBlaze()
    }

    @Test fun `zero precedes streaming and missing samples never trigger competing I2C reads`() {
        rig.runLoops({}, {})
        val order = inOrder(stream, rig.physical)
        order.verify(stream).initialize(rig.hardware)
        order.verify(rig.physical).setPose(Pose.zero())
        order.verify(stream).start(rig.hardware)
        order.verify(stream, times(2)).fresh()
        order.verify(stream).close()
        verify(stream, times(2)).beginFrame()
        verify(rig.hub, never()).bulkData
        verify(rig.physical, never()).update()
        verify(rig.telemetry).addData("Blaze Pinpoint", "Unavailable or stale")
    }

    @Test fun `held Auto Dog loses pose on stale feedback and recovers on the next fresh sample`() {
        val dog = mock(TeleOpAutoDog::class.java)
        val chase = TeleOpTestRig(autoDog = dog, runFrameworkLoop = true, useMatchDefault = true)
        doReturn(stream).`when`(chase.op).createBlaze()
        val pose = Pose(1.0, 2.0, 0.0)
        val state = MotionState.zero().withPose(pose)
        doReturn(BlazeSession.Sample(1.0, state), null, BlazeSession.Sample(22.0, state))
            .`when`(stream).fresh()
        chase.runLoops({ chase.op.gamepad2.a = true }, {}, {})
        val order = inOrder(dog)
        order.verify(dog).update(pose)
        order.verify(dog).update(null)
        order.verify(dog).update(pose)
    }

    @Test fun `failed startup closes Blaze once and preserves the original failure`() {
        val failure = IllegalStateException("start failed")
        doThrow(failure).`when`(stream).start(rig.hardware)
        doThrow(IllegalStateException("close failed")).`when`(stream).close()
        // NextFTC rethrows lifecycle exceptions as RuntimeException.
        val thrown = assertThrows(RuntimeException::class.java) { rig.runLoops({}) }
        assertEquals(failure.message, thrown.message)
        verify(stream).close()
        assertEquals("close failed", thrown.suppressed.single().message)
    }
}
