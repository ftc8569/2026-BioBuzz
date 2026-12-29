package org.firstinspires.ftc.teamcode.vision

import org.junit.Assert.*
import org.junit.Test
import com.qualcomm.hardware.limelightvision.Limelight3A
import org.mockito.Mockito.*
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

class SnapScriptVisionTest {
    @Test fun shutdownWaitsForLastCameraWriteBeforeReturning() {
        val camera = mock(Limelight3A::class.java)
        val clearing = CountDownLatch(1)
        val release = CountDownLatch(1)
        `when`(camera.updatePythonInputs(any(DoubleArray::class.java))).thenAnswer {
            clearing.countDown()
            release.await(2, TimeUnit.SECONDS)
        }
        val vision = SnapScriptVision(camera)
        vision.start()
        val stopping = kotlin.concurrent.thread { vision.stop() }
        try {
            assertTrue(clearing.await(2, TimeUnit.SECONDS))
            stopping.join(50)
            assertTrue(stopping.isAlive)
        } finally {
            release.countDown()
            stopping.join(2000)
        }
        assertFalse(stopping.isAlive)
        verify(camera).stop()
    }

    @Test fun shutdownReturnsPromptlyWhenTheCameraHangs() {
        val camera = mock(Limelight3A::class.java)
        val entered = CountDownLatch(1)
        val release = CountDownLatch(1)
        val finished = CountDownLatch(1)
        `when`(camera.updatePythonInputs(any(DoubleArray::class.java))).thenAnswer {
            entered.countDown()
            release.await(10, TimeUnit.SECONDS)
            finished.countDown()
            false
        }
        val vision = SnapScriptVision(camera)
        vision.start()
        val stopping = kotlin.concurrent.thread { vision.stop() }
        try {
            assertTrue(entered.await(2, TimeUnit.SECONDS))
            stopping.join(800)
            assertFalse(stopping.isAlive)
            verify(camera).stop()
        } finally {
            release.countDown()
        }
        // The late write must not stop the camera again under the next session.
        assertTrue(finished.await(2, TimeUnit.SECONDS))
        verify(camera, after(50).times(1)).stop()
        assertEquals("Stopped", vision.read().status)
    }

    @Test fun shutdownReturnsPromptlyWhenARoutineCameraWriteIsHanging() {
        val camera = mock(Limelight3A::class.java)
        val result = mock(com.qualcomm.hardware.limelightvision.LLResult::class.java)
        `when`(result.pipelineIndex).thenReturn(HiveVisionTuning.pipeline)
        `when`(result.pythonOutput).thenReturn(DoubleArray(32))
        `when`(camera.latestResult).thenReturn(result)
        val entered = CountDownLatch(1)
        val release = CountDownLatch(1)
        `when`(camera.updatePythonInputs(any(DoubleArray::class.java))).thenAnswer {
            entered.countDown()
            release.await(10, TimeUnit.SECONDS)
        }
        val vision = SnapScriptVision(camera)
        vision.start()
        try {
            assertTrue(entered.await(2, TimeUnit.SECONDS))
            val stopping = kotlin.concurrent.thread { vision.stop() }
            stopping.join(800)
            assertFalse(stopping.isAlive)
            verify(camera).stop()
        } finally {
            release.countDown()
        }
    }

    @Test fun paddedOutputDecodesCameraToRobotAndHiveVisibility() {
        val raw = DoubleArray(32)
        doubleArrayOf(5.0, 1.0, 2.0, .4, 90.0, 0.0, -50.0, 1000.0).copyInto(raw)
        val pose = SnapScriptPacket.decode(raw, .1, .2, Math.PI / 2)!!
        assertEquals(.9, pose.robot.xMeters, 1e-9)
        assertEquals(1.8, pose.robot.yMeters, 1e-9)
        assertEquals(0.0, pose.robot.headingRadians, 1e-9)
        assertNull(pose.redAngle)
        assertEquals(Math.toRadians(-50.0), pose.blueAngle!!, 1e-9)
        assertNull(SnapScriptPacket.decode(doubleArrayOf(0.0,0.0,0.0,0.0,0.0,0.0,0.0,1.0),0.0,0.0,0.0))
    }

    @Test fun clockwiseNativeVisionHeadingBecomesCounterclockwiseBeforeMountOffset() {
        val raw=doubleArrayOf(5.0,1.0,2.0,.4,60.0,0.0,-50.0,1000.0)
        val packet=SnapScriptPacket.decode(raw,.1,.2,Math.PI/2)!!
        val heading=Math.PI/6
        assertEquals(heading,packet.robot.headingRadians,1e-9)
        assertEquals(1.0-kotlin.math.cos(heading)*.1+kotlin.math.sin(heading)*.2,packet.robot.xMeters,1e-9)
        assertEquals(2.0-kotlin.math.sin(heading)*.1-kotlin.math.cos(heading)*.2,packet.robot.yMeters,1e-9)
    }

    @Test fun nativeHeadingCalibrationUsesClockwiseQuarterTurnAndCorrectLeverArm() {
        val raw=doubleArrayOf(5.0,1.0,2.0,.4,90.0,0.0,-50.0,1000.0)
        val offset=Math.toRadians(HiveVisionTuning.limelightHeadingOffsetDegrees)
        val packet=SnapScriptPacket.decode(raw,.1,.2,Math.PI/2,-1.0,offset)!!
        assertEquals(-Math.PI/2,packet.robot.headingRadians,1e-9)
        assertEquals(.8,packet.robot.xMeters,1e-9)
        assertEquals(2.1,packet.robot.yMeters,1e-9)
        raw[0]=13.0
        // Gyro orientation is already calibrated to the field, so native offsets are bypassed.
        assertEquals(0.0,SnapScriptPacket.decode(raw,0.0,0.0,Math.PI/2,-1.0,offset)!!.robot.headingRadians,1e-9)
    }

    @Test fun fieldAlignedGyroHeadingIsNotInvertedAgain() {
        // The gyro-constrained solver constructs its rotation from field-aligned CCW inputs.
        val raw=doubleArrayOf(13.0,1.0,2.0,.4,120.0,0.0,-50.0,1000.0)
        assertEquals(Math.PI/6,SnapScriptPacket.decode(raw,0.0,0.0,Math.PI/2)!!.robot.headingRadians,1e-9)
    }

    @Test fun fusionCorrectsAtCaptureInsteadOfDraggingMovingRobotBackward() {
        val fusion = VisionOdometryFusion()
        fusion.update(0.0, RobotPose(0.0,0.0,0.0), null, .5)
        fusion.update(100.0, RobotPose(1.0,0.0,0.0), null, .5)
        val vision = TimedVisionPose(RobotPose(.2,0.0,0.0),0.0,10.0)
        val pose = fusion.update(200.0, RobotPose(2.0,0.0,0.0), vision, .5)
        assertEquals(2.1,pose.xMeters,1e-9)
        assertEquals(2.1,fusion.update(210.0,RobotPose(2.0,0.0,0.0),vision,.5).xMeters,1e-9)
    }

    @Test fun fusionRotatesFutureTranslationIntoVisionFrameDuringDropout() {
        val fusion = VisionOdometryFusion(maxPositionErrorMeters = 20.0, maxHeadingErrorDegrees = 90.0)
        val start=RobotPose(2.0,3.0,0.0)
        val vision=TimedVisionPose(RobotPose(10.0,20.0,Math.PI/2),100.0,1.0)
        fusion.update(100.0,start,vision,1.0)
        // Pinpoint moves +X in its own frame; in the field this is +Y.
        val moved=fusion.update(200.0,RobotPose(3.0,3.0,.2),null,.15)
        assertEquals(10.0,moved.xMeters,1e-9)
        assertEquals(21.0,moved.yMeters,1e-9)
        assertEquals(Math.PI/2+.2,moved.headingRadians,1e-9)
        // Duplicate frames cannot re-apply a correction.
        val repeated=fusion.update(210.0,RobotPose(3.0,3.0,.2),vision,1.0)
        assertEquals(moved,repeated)
    }

    @Test fun fusionBlendsHeadingAroundCapturePositionAndRotatesDelayedMotion() {
        val fusion = VisionOdometryFusion(maxHeadingErrorDegrees = 90.0)
        fusion.update(100.0,RobotPose(2.0,3.0,0.0),null,.5)
        val vision=TimedVisionPose(RobotPose(2.0,3.0,Math.PI/2),100.0,1.0)
        val moved=fusion.update(200.0,RobotPose(3.0,3.0,0.0),vision,.5)
        assertEquals(2.0+kotlin.math.sqrt(.5),moved.xMeters,1e-9)
        assertEquals(3.0+kotlin.math.sqrt(.5),moved.yMeters,1e-9)
        assertEquals(Math.PI/4,moved.headingRadians,1e-9)
        fusion.reset()
        assertEquals(RobotPose(3.0,3.0,0.0),fusion.update(300.0,RobotPose(3.0,3.0,0.0),null,.5))
    }

    @Test fun fusionRejectsUnalignedHistoryAndWrapsHeading() {
        val fusion = VisionOdometryFusion()
        val odom = RobotPose(0.0,0.0,Math.toRadians(179.0))
        fusion.update(100.0,odom,null,.5)
        val stale = TimedVisionPose(RobotPose(10.0,0.0,0.0),0.0,1.0)
        assertEquals(0.0,fusion.update(110.0,odom,stale,.5).xMeters,1e-9)
        val observation = TimedVisionPose(RobotPose(0.0,0.0,Math.toRadians(-179.0)),110.0,2.0)
        val corrected = fusion.update(120.0,odom,observation,.5)
        assertEquals(Math.PI, kotlin.math.abs(corrected.headingRadians),1e-8)
    }
}

class VisionProjectionTest {
    @Test fun visionProjectionAlignsOdometryAxesAndCompensatesForMotion() {
        val fusion = VisionOdometryFusion(maxPositionErrorMeters = 4.0, maxHeadingErrorDegrees = 90.0)
        fusion.update(0.0, RobotPose(0.0, 0.0, 0.0), null, .15)
        val vision = TimedVisionPose(RobotPose(2.0, 3.0, Math.PI / 2), 0.0, 1.0)
        val current = RobotPose(1.0, 0.0, .2)
        val idle = fusion.update(100.0, current, vision, .15)
        assertNull(fusion.poseForAim)
        // Enabling aim during the same camera frame projects without blending again.
        assertEquals(idle, fusion.update(110.0, current, vision, .15, projectForAim = true))
        val result = fusion.poseForAim!!
        assertEquals(2.0, result.xMeters, 1e-9)
        assertEquals(4.0, result.yMeters, 1e-9)
        assertEquals(Math.PI / 2 + .2, result.headingRadians, 1e-9)
    }

    @Test fun interpolatesAcrossHistoryWrapAndPrunesExpiredCaptures() {
        val fusion = VisionOdometryFusion(maxPositionErrorMeters = 2000.0)
        repeat(1100) { fusion.update(it.toDouble(), RobotPose(it.toDouble(), 0.0, 0.0), null, .15) }
        val current = RobotPose(1099.0, 0.0, 0.0)
        val capture = TimedVisionPose(RobotPose(10.0, 0.0, 0.0), 1023.5, 1.0)
        fusion.update(1099.0, current, capture, .15, projectForAim = true)
        assertEquals(85.5, fusion.poseForAim!!.xMeters, 1e-9)
        fusion.update(3100.0, current, capture, .15, projectForAim = true)
        assertNull(fusion.poseForAim)
    }

    @Test fun reusedSensorFrameDoesNotEvictCaptureHistory() {
        val fusion = VisionOdometryFusion()
        val origin = RobotPose(0.0, 0.0, 0.0)
        val current = RobotPose(0.1, 0.0, 0.0)
        fusion.update(0.0, origin, null, 0.0)
        repeat(1500) { fusion.update(10.0, current, null, 0.0) }
        val capture = TimedVisionPose(origin, 0.0, 1.0)
        fusion.update(10.0, current, capture, 0.0, projectForAim = true)
        assertEquals(0.1, fusion.poseForAim!!.xMeters, 1e-9)
    }

    @Test fun captureAtRepeatedTimestampKeepsFirstRemainingSample() {
        val fusion = VisionOdometryFusion(maxPositionErrorMeters = 15.0)
        fusion.update(0.0, RobotPose(0.0, 0.0, 0.0), null, .15)
        fusion.update(0.0, RobotPose(1.0, 0.0, 0.0), null, .15)
        val current = RobotPose(2.0, 0.0, 0.0)
        val capture = TimedVisionPose(RobotPose(10.0, 0.0, 0.0), 0.0, 1.0)
        fusion.update(.1, current, capture, .0, projectForAim = true)
        assertEquals(12.0, fusion.poseForAim!!.xMeters, 1e-9)
        repeat(1020) { fusion.update((it + 2) * .1, current, null, .15) }
        fusion.update(103.0, current, capture, .0, projectForAim = true)
        fusion.update(104.0, current, capture, .0, projectForAim = true)
        assertEquals(11.0, fusion.poseForAim!!.xMeters, 1e-9)
        fusion.reset()
        fusion.update(0.0, RobotPose(3.0, 0.0, 0.0), null, .15)
        fusion.update(.1, current, capture, .0, projectForAim = true)
        assertEquals(9.0, fusion.poseForAim!!.xMeters, 1e-9)
    }

    @Test fun rejectsAnOldCaptureEvenWhenItWasReceivedRecently() {
        val fusion = VisionOdometryFusion()
        val odometry = RobotPose(0.0, 0.0, 0.0)
        fusion.update(0.0, odometry, null, 1.0)
        val old = TimedVisionPose(RobotPose(.2, 0.0, 0.0), 10.0, 1.0, receivedMillis = 300.0)
        assertEquals(odometry, fusion.update(300.0, odometry, old, 1.0, projectForAim = true))
        assertNull(fusion.poseForAim)
        assertEquals("Stale capture", fusion.rejection)
    }

    @Test fun futureCaptureOutsideUncertaintyStaysRejectedAsOdometryCatchesUp() {
        val fusion = VisionOdometryFusion()
        val odometry = RobotPose(0.0, 0.0, 0.0)
        val future = TimedVisionPose(RobotPose(.2, 0.0, 0.0), 120.0, 1.0, 5.0, receivedMillis = 100.0)
        fusion.update(100.0, odometry, future, 1.0, projectForAim = true)
        assertEquals("Capture is in the future", fusion.rejection)
        assertEquals(odometry, fusion.update(130.0, odometry, future, 1.0, projectForAim = true))
        assertNull(fusion.poseForAim)
    }

    @Test fun waitsForOdometryAtCaptureEvenAfterControllerClockCatchesUp() {
        val fusion = VisionOdometryFusion()
        val start = RobotPose(0.0, 0.0, 0.0)
        val capture = TimedVisionPose(RobotPose(.2, 0.0, 0.0), 105.0, 1.0, 10.0, receivedMillis = 100.0)
        assertEquals(start, fusion.update(100.0, start, capture, 1.0, projectForAim = true, nowMillis = 108.0))
        assertNull(fusion.poseForAim)
        val moved = RobotPose(.2, 0.0, 0.0)
        fusion.update(110.0, moved, capture, 1.0, projectForAim = true)
        assertEquals(.3, fusion.poseForAim!!.xMeters, 1e-9)
    }

    @Test fun gatesOutliersAgainstPriorBeforeTheyCanAffectBothPoseConsumers() {
        val fusion = VisionOdometryFusion()
        val odometry = RobotPose(0.0, 0.0, 0.0)
        val far = TimedVisionPose(RobotPose(.5, 0.0, 0.0), 100.0, 1.0)
        assertEquals(odometry, fusion.update(100.0, odometry, far, 1.0, projectForAim = true))
        assertNull(fusion.poseForAim)
        assertEquals("Camera pose disagrees with odometry", fusion.rejection)
        val wrongHeading = TimedVisionPose(RobotPose(.1, 0.0, Math.toRadians(20.0)), 110.0, 2.0)
        assertEquals(odometry, fusion.update(110.0, odometry, wrongHeading, 1.0, projectForAim = true))
        assertNull(fusion.poseForAim)
        val good = TimedVisionPose(RobotPose(.2, 0.0, 0.0), 120.0, 3.0)
        assertEquals(good.pose, fusion.update(120.0, odometry, good, 1.0, projectForAim = true))
        assertEquals(good.pose, fusion.poseForAim)
    }

    @Test fun invalidOdometryHoldsDisplayClearsAimAndDoesNotBridgeHistory() {
        val fusion = VisionOdometryFusion()
        val odometry = RobotPose(0.0, 0.0, 0.0)
        val capture = TimedVisionPose(RobotPose(.2, 0.0, 0.0), 100.0, 1.0)
        fusion.update(100.0, odometry, capture, 1.0, projectForAim = true)
        assertNotNull(fusion.poseForAim)
        val invalid = RobotPose(Double.NaN, 0.0, 0.0)
        assertEquals(capture.pose, fusion.update(110.0, invalid, capture, 1.0, projectForAim = true))
        assertNull(fusion.poseForAim)
        assertEquals(odometry, fusion.update(120.0, odometry, capture, 1.0, projectForAim = true))
        assertNull(fusion.poseForAim)
        val fresh = capture.copy(captureMillis = 125.0, frameId = 2.0)
        assertEquals(fresh.pose, fusion.update(130.0, odometry, fresh, 1.0, projectForAim = true))
        assertEquals(fresh.pose, fusion.poseForAim)
    }
}
