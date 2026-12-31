package org.firstinspires.ftc.teamcode.teleop.vision

import com.pedropathing.math.Pose
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.vision.*
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*

class HiveFieldVisionTest {
    @Test fun pipelineEightRecordedCenteredRedHiveIgnoresLegacyInvertedMount() {
        val oldRoll = HiveCameraMount.rollDegrees
        val oldForward = HiveCameraMount.forwardInches
        try {
            HiveCameraMount.rollDegrees = 180.0
            HiveCameraMount.forwardInches = 0.0
            // First recorded frame, four centered tags 30..33, optical X yaw 178.073°.
            val output = doubleArrayOf(3.0, -.270, 1.157, .211, 178.073, 56.116, 0.0, 10.0)
            val packet = SnapScriptReader(8) { true }.process(output, 100.0, 0, 37.62, null)!!.packet!!
            val pose = packet.robot
            assertEquals(-91.927, Math.toDegrees(pose.headingRadians), .001)
            assertEquals(1.2913, pose.yMeters, .001)
            val target = HiveAutoAim.upperCell(HiveColor.RED, packet.redAngle!!)!!.point
            val dx = target.x - pose.xMeters - .024101 * kotlin.math.cos(pose.headingRadians)
            val dy = target.y - pose.yMeters - .024101 * kotlin.math.sin(pose.headingRadians)
            assertEquals(-1.55, Math.toDegrees(kotlin.math.atan2(dy, dx) - pose.headingRadians), .1)
        } finally {
            HiveCameraMount.rollDegrees = oldRoll
            HiveCameraMount.forwardInches = oldForward
        }
    }

    @Test fun rejectedFrameCannotSwapUpperCellAndPinpointDropoutKeepsFieldAlignment() {
        var now = 100.0
        val camera = mock(SnapScriptVision::class.java)
        val vision = TeleOpVision(camera) { now }
        fun step(x: Double, angle: Double, ready: Boolean = true) {
            val packet = SnapScriptPacket(Vec3(x, .2, .25), RobotPose(x, .2, 1.0), angle, null, now, false)
            `when`(camera.read()).thenReturn(SnapVisionFrame(packet, now, 1.0, now))
            vision.update(Pose.zero(), now, false, ready)
            now += 100.0
        }
        step(1.0, 0.0)
        step(1.0, 0.0)
        val aligned = vision.fusedFieldPose
        assertNull(vision.redBearing) // A target behind the lens cannot steer.
        step(-1.0, 1.0)
        assertNull(vision.redBearing)
        assertEquals(aligned, vision.fusedFieldPose)
        step(1.0, 0.0, false)
        step(-1.0, 1.0)
        assertEquals(aligned, vision.fusedFieldPose)
        assertNull(vision.redBearing)
    }

    @Test fun twoConsistentRelativeBearingsCanTrackWhileOdometryDisagrees() {
        var now = 100.0
        val camera = mock(SnapScriptVision::class.java)
        val vision = TeleOpVision(camera) { now }
        fun read(pose: RobotPose, lens: Vec3) {
            val packet = SnapScriptPacket(lens, pose, 1.0, null, now, false)
            `when`(camera.read()).thenReturn(SnapVisionFrame(packet, now, 1.0, now))
            vision.update(Pose.zero(), now, false)
            now += 120.0
        }
        val origin = RobotPose(0.0, 0.0, 0.0)
        read(origin, Vec3(.134391, 0.0, .22))
        val goal = Vec3(-12.75 * .0254, 19.27 * .0254, 53.5 * .0254)
        val displaced = RobotPose(goal.x - 1.024101, goal.y - .1, 0.0)
        val lens = Vec3(displaced.xMeters + .134391, displaced.yMeters, .22)
        read(displaced, lens)
        assertNull(vision.redBearing)
        read(displaced, lens)
        assertEquals(kotlin.math.atan(.1), vision.redBearing!!, 1e-8)
        assertEquals(origin, vision.fusedFieldPose)
        assertNull(vision.poseForAim)
    }

    @Test fun targetTracksTranslationDuringServoMotionAndRejectsIsolatedCameraJumps() {
        var now = 100.0
        val camera = mock(SnapScriptVision::class.java)
        val vision = TeleOpVision(camera) { now }
        val cell = Vec3(-12.75 * .0254, 19.27 * .0254, 53.5 * .0254)
        fun step(strafe: Double, error: Double, fieldX: Double) {
            val packet = SnapScriptPacket(Vec3(cell.x - .88971, cell.y - error, .21),
                RobotPose(fieldX, .0, .0), 1.0, null, now, false)
            `when`(camera.read()).thenReturn(SnapVisionFrame(packet, now, 1.0, now))
            vision.update(Pose(.0, strafe / .0254, .0), now, false)
            now += 100.0
        }
        step(.0, .0, .0)
        step(.0, .0, 1.0)
        assertEquals(.0, vision.redBearing!!, 1e-8)
        step(.0, .3, .0) // A single bad relative measurement, even on an accepted field pose.
        assertEquals(.0, vision.redBearing!!, 1e-8)
        vision.pauseLocalization(400)
        step(.1, .3, .0)
        assertEquals(-kotlin.math.atan(.1), vision.redBearing!!, 1e-8)
        step(.2, .3, .0)
        assertEquals(-kotlin.math.atan(.2), vision.redBearing!!, 1e-8)
        now += 800
        `when`(camera.read()).thenReturn(SnapVisionFrame())
        vision.update(Pose(.0, .4 / .0254, .0), now, false)
        assertTrue(vision.redUsingMemory)
        assertEquals(-kotlin.math.atan(.4), vision.redBearing!!, 1e-8)
        now += 3000
        vision.update(Pose(.0, -.25 / .0254, .0), now, false)
        assertEquals(kotlin.math.atan(.25), vision.redBearing!!, 1e-8)
        now += 100
        step(.0, .0, .0)
        assertFalse(vision.redUsingMemory)
        assertEquals(.0, vision.redBearing!!, 1e-8)
        `when`(camera.read()).thenReturn(SnapVisionFrame())
        assertNull(vision.poseForAim)
        vision.update(Pose.zero(), now + 10, false, odometryReady = false)
        vision.update(Pose.zero(), now + 20, false)
        assertNull(vision.redBearing)
    }

    @Test fun podOffsetsUseMillimetersWhilePedroStillUsesInches() {
        val config = Constants.localizerConfig
        assertEquals(DistanceUnit.MM, config.offsetUnits.get())
        assertEquals(-126.0, config.xPodOffset.get(), 0.0)
        assertEquals(24.0, config.yPodOffset.get(), 0.0)
        assertEquals("REVERSED", config.xPodDirection.get().name)
        assertEquals("REVERSED", config.yPodDirection.get().name)
        assertEquals(DistanceUnit.INCH, config.globalDistanceUnit.get())
    }

    @Test fun pipelineEightOpticalYawAndRotatingLensRecoverStationaryWheelbase() {
        val reader = SnapScriptReader { true }
        // Synthetic outputs from the Python solver at chassis yaw 0, including the upright mount.
        for ((index, values) in listOf(
            doubleArrayOf(0.0, .134391, 0.0, -90.0),
            doubleArrayOf(90.0, .024101, .110290, 0.0),
            doubleArrayOf(-90.0, .024101, -.110290, -180.0),
            doubleArrayOf(35.0, .11444528, .06325975, -55.0)
        ).withIndex()) {
            val raw = doubleArrayOf(7.0, values[1], values[2], .299853, values[3], 40.0, -35.0, 50.0 + index)
            val packet = reader.process(raw, 200.0 + index, 0, 37.62, null)!!.packet!!
            val pose = packet.atTurretYaw(Math.toRadians(values[0])).robot
            assertEquals(0.0, pose.xMeters, 1e-8)
            assertEquals(0.0, pose.yMeters, 1e-8)
            assertEquals(0.0, pose.headingRadians, 1e-8)
        }
    }

    @Test fun distantStartNeedsIndependentConsistentCapturesAndKeepsSubsequentMotion() {
        val fusion = VisionOdometryFusion(autoAlign = true)
        val zero = RobotPose(0.0, 0.0, 0.0)
        val first = TimedVisionPose(RobotPose(1.0, 0.5, Math.PI / 2), 100.0, 1.0)
        fun step(t: Double, x: Double, frame: TimedVisionPose?) =
            fusion.update(t, zero.copy(xMeters = x), frame, .15)
        step(100.0, 0.0, null)
        step(150.0, .2, first)
        step(200.0, .4, first)
        assertFalse(fusion.alignedToCamera)
        val second = TimedVisionPose(RobotPose(1.0, .9, Math.PI / 2), 200.0, 2.0)
        val now = step(250.0, .6, second)
        assertTrue(fusion.alignedToCamera)
        assertEquals(1.0, now.xMeters, 1e-9)
        assertEquals(1.1, now.yMeters, 1e-9)
        assertEquals(1.2, step(300.0, .7, TimedVisionPose(zero, 300.0, 3.0)).yMeters, 1e-9)
        assertNotNull(fusion.rejection)
        assertEquals(1.3, step(350.0, .8, null).yMeters, 1e-9)
    }

    @Test fun belowFloorSolveDoesNotAnchorOdometryButKeepsTip() {
        val camera = mock(SnapScriptVision::class.java)
        val vision = TeleOpVision(camera) { 100.0 }
        val packet = SnapScriptPacket(Vec3(.1, 0.0, -.138), RobotPose(.1, 0.0, 0.0), 0.0, null, 1.0, false)
        `when`(camera.read()).thenReturn(SnapVisionFrame(packet, 100.0, 1.0, 100.0))
        vision.update(Pose.zero(), 100.0, true)
        assertNull(vision.poseForAim)
        assertEquals(0.0, vision.fusedFieldPose.xMeters, 0.0)
        assertEquals(0.0, vision.frame.packet?.redAngle)
        assertTrue(vision.frame.status.contains("below floor"))
    }

    @Test fun tipsRemainIndependentWhenTurretMovesAndFramesExpire() {
        val camera = mock(SnapScriptVision::class.java)
        var now = 100.0
        val vision = TeleOpVision(camera) { now }
        val packet = SnapScriptPacket(Vec3(.134391, 0.0, .3), RobotPose(0.0, 0.0, 0.0), 0.0, null, 1.0, false)
        fun show(frame: SnapVisionFrame, red: String, blue: String) {
            `when`(camera.read()).thenReturn(frame)
            vision.update(Pose.zero(), now, true)
            val telemetry = mock(Telemetry::class.java)
            vision.addTelemetry(telemetry)
            verify(telemetry).addData("Red HIVE", red)
            verify(telemetry).addData("Blue HIVE", blue)
        }
        vision.setTurretYaw(null)
        show(SnapVisionFrame(packet, now, 1.0, now), "Live: opposite side down", "Not visible | Last: unknown")
        assertNull(vision.poseForAim)
        vision.setTurretYaw(0.4)
        vision.pauseLocalization(500)
        now = 200.0
        val blue = SnapVisionFrame(packet.copy(redAngle = null, blueAngle = 0.0), now - 164.0, 1.0, now)
        show(blue, "Not visible | Last: opposite side down", "Live: audience side down")
        assertNull(vision.poseForAim)
        now = 320.0
        show(blue, "Not visible | Last: opposite side down", "Live: audience side down")
        now = 500.0
        show(blue, "Not visible | Last: opposite side down", "Not visible | Last: audience side down")
        vision.reset()
        show(SnapVisionFrame(), "Not visible | Last: unknown", "Not visible | Last: unknown")
    }
}
