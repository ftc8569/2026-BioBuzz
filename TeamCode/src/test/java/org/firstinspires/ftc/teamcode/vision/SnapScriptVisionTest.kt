package org.firstinspires.ftc.teamcode.vision

import org.junit.Assert.*
import org.junit.Test

class SnapScriptVisionTest {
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
        val fusion=VisionOdometryFusion()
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
        val fusion=VisionOdometryFusion()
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
        val fusion=VisionOdometryFusion()
        fusion.update(0.0,RobotPose(0.0,0.0,0.0),null,.15)
        fusion.update(100.0,RobotPose(1.0,0.0,.2),null,.15)
        val result=fusion.projectVisionToNow(RobotPose(1.0,0.0,.2),
            TimedVisionPose(RobotPose(2.0,3.0,Math.PI/2),0.0,1.0))!!
        assertEquals(2.0,result.xMeters,1e-9)
        assertEquals(4.0,result.yMeters,1e-9)
        assertEquals(Math.PI/2+.2,result.headingRadians,1e-9)
    }

    @Test fun interpolatesAcrossHistoryWrapAndPrunesExpiredCaptures() {
        val fusion = VisionOdometryFusion()
        repeat(1100) { fusion.update(it.toDouble(), RobotPose(it.toDouble(), 0.0, 0.0), null, .15) }
        val current = RobotPose(1099.0, 0.0, 0.0)
        val capture = TimedVisionPose(RobotPose(10.0, 0.0, 0.0), 1023.5, 1.0)
        assertEquals(85.5, fusion.projectVisionToNow(current, capture)!!.xMeters, 1e-9)
        assertNull(fusion.projectVisionToNow(current, capture.copy(captureMillis = 75.0)))
        fusion.update(3100.0, current, null, .15)
        assertNull(fusion.projectVisionToNow(current, capture))
    }

    @Test fun captureAtRepeatedTimestampKeepsFirstRemainingSample() {
        val fusion = VisionOdometryFusion()
        fusion.update(0.0, RobotPose(0.0, 0.0, 0.0), null, .15)
        fusion.update(0.0, RobotPose(1.0, 0.0, 0.0), null, .15)
        val current = RobotPose(2.0, 0.0, 0.0)
        val capture = TimedVisionPose(RobotPose(10.0, 0.0, 0.0), 0.0, 1.0)
        assertEquals(12.0, fusion.projectVisionToNow(current, capture)!!.xMeters, 1e-9)
        repeat(1023) { fusion.update(it + 1.0, current, null, .15) }
        assertEquals(11.0, fusion.projectVisionToNow(current, capture)!!.xMeters, 1e-9)
        fusion.reset()
        fusion.update(0.0, RobotPose(3.0, 0.0, 0.0), null, .15)
        assertEquals(9.0, fusion.projectVisionToNow(current, capture)!!.xMeters, 1e-9)
    }
}
