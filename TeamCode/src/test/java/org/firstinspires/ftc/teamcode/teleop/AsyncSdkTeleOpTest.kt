package org.firstinspires.ftc.teamcode.teleop

import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DigitalChannel
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog
import org.firstinspires.ftc.teamcode.hardware.AsyncSdkReads
import org.firstinspires.ftc.teamcode.hardware.HubFrame
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*

class AsyncSdkTeleOpTest {
    private val rig = TeleOpTestRig(runFrameworkLoop = true, useMatchDefault = true)
    private val stream = mock(AsyncSdkReads::class.java)

    init {
        val frame = mock(HubFrame::class.java)
        doReturn(frame).`when`(stream).beginFrame()
        doReturn(stream).`when`(rig.op).createReader(listOf(rig.hub))
    }

    @Test fun `zero precedes streaming and missing samples never trigger competing I2C reads`() {
        rig.runLoops({}, {})
        val order = inOrder(stream, rig.physical)
        order.verify(rig.physical).setPose(Pose.zero())
        order.verify(stream).start()
        order.verify(stream, times(2)).fresh()
        verify(stream).close()
        verify(stream, times(2)).beginFrame()
        verify(rig.hub, never()).bulkData
        verify(rig.physical, never()).update()
        verify(rig.telemetry).addData("SDK Pinpoint", "Unavailable or stale")
    }

    @Test fun `async frame uses the configured bulk ports with no synchronous sensor getters`() {
        val r = TeleOpTestRig(runFrameworkLoop = true, useMatchDefault = true, showDetails = true)
        val packet = mock(LynxModule.BulkData::class.java)
        val beam = mock(DigitalChannel::class.java)
        `when`(beam.connectionInfo).thenReturn("USB module 1; digital port 2")
        `when`(r.hardware.tryGet(DigitalChannel::class.java, "pollen1")).thenReturn(beam)
        `when`(r.motors[5].portNumber).thenReturn(3)
        doReturn(stream).`when`(r.op).createReader(listOf(r.hub))
        doReturn(HubFrame(0, arrayOf(packet))).`when`(stream).beginFrame()
        r.runLoops({ r.op.gamepad1.right_bumper = true })
        verify(packet).getDigitalChannelState(2)
        verify(packet).getMotorVelocity(0)
        verify(packet).getMotorVelocity(3)
        verify(beam, never()).state
        verify(r.hub, never()).bulkData
        r.motors.forEach { verify(it, never()).velocity }
    }

    @Test fun `held Auto Dog loses pose on stale feedback and recovers on the next fresh sample`() {
        val dog = mock(TeleOpAutoDog::class.java)
        val chase = TeleOpTestRig(autoDog = dog, runFrameworkLoop = true, useMatchDefault = true)
        doReturn(stream).`when`(chase.op).createReader(listOf(chase.hub))
        val pose = Pose(1.0, 2.0, 0.0)
        val state = MotionState.zero().withPose(pose)
        doReturn(AsyncSdkReads.PoseSample(0L, 1.0, state, 4.001), null, AsyncSdkReads.PoseSample(0L, 22.0, state, 4.022))
            .`when`(stream).fresh()
        chase.runLoops({ chase.op.gamepad2.a = true }, {}, {})
        val order = inOrder(dog)
        order.verify(dog).update(pose, 4.001)
        order.verify(dog).update(null)
        order.verify(dog).update(pose, 4.022)
    }

    @Test fun `stop during bulk read abandons the frame and closes the reader without reporting a fault`() {
        doThrow(AsyncSdkReads.ReadFailure("Bulk read failed on hub 173")).`when`(stream).beginFrame()
        rig.runLoops({ doReturn(true).`when`(rig.op).isStopRequested })
        verify(stream).beginFrame()
        verify(stream, never()).fresh()
        verify(stream).close()
        verify(rig.motors.first(), atLeastOnce()).power = 0.0
    }

    @Test fun `bulk read failure during active control still aborts and reports the hub`() {
        doThrow(AsyncSdkReads.ReadFailure("Bulk read failed on hub 3")).`when`(stream).beginFrame()
        val thrown = assertThrows(RuntimeException::class.java) { rig.runLoops({}) }
        assertEquals("Bulk read failed on hub 3", thrown.message)
        verify(stream).close()
    }

    @Test fun `failed startup closes the reader once and preserves the original failure`() {
        val failure = IllegalStateException("start failed")
        doThrow(failure).`when`(stream).start()
        doThrow(IllegalStateException("close failed")).`when`(stream).close()
        // NextFTC rethrows lifecycle exceptions as RuntimeException.
        val thrown = assertThrows(RuntimeException::class.java) { rig.runLoops({}) }
        assertEquals(failure.message, thrown.message)
        verify(stream).close()
        assertEquals("close failed", thrown.suppressed.single().message)
    }
}
