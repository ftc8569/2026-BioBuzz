package org.firstinspires.ftc.teamcode.teleop.vision

import com.pedropathing.math.Pose
import com.bylazar.field.FieldManager
import com.bylazar.field.Line
import org.firstinspires.ftc.teamcode.vision.*
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*

class TurretVisionTest {
    @Test fun dashboardTracksChassisAsTurretCounterRotatesAndRedTipChanges() {
        var now = 100.0
        val camera = mock(SnapScriptVision::class.java)
        val vision = TeleOpVision(camera) { now }
        fun sample(degrees: Double, turretFieldDegrees: Double, red: Double?) {
            val packet = SnapScriptPacket(Vec3(.134391, 0.0, .3),
                RobotPose(0.0, 0.0, Math.toRadians(turretFieldDegrees)), red, null, now, false)
            `when`(camera.read()).thenReturn(SnapVisionFrame(packet, now, 1.0, now))
            vision.update(Pose(0.0, 0.0, Math.toRadians(degrees)), now, false)
        }
        sample(0.0, 0.0, 0.0)
        assertNull(vision.redBearing)
        vision.setTurretYaw(-Math.PI / 2)
        vision.pauseLocalization(200)
        now = 200.0
        sample(45.0, 0.0, 1.0)
        assertNull(vision.plotFrame.packet)
        assertNull(vision.redBearing)
        assertEquals(1.0, vision.frame.packet?.redAngle)
        now = 350.0
        // A small servo tracking error cannot turn the green chassis arrow.
        sample(90.0, 4.0, null)
        assertNull(vision.redBearing)
        assertNotNull(vision.plotFrame.packet)
        assertEquals(Math.PI / 2, vision.fusedFieldPose.headingRadians, 1e-9)
        val field = FieldManager()
        VisionFieldPlot(field).draw(vision.odometryFieldPose, vision.plotFrame, vision.fusedFieldPose)
        val shaft = field.lastCanvas.items.filterIsInstance<Line>().first { it.style.outlineFill == VisionFieldPlot.FUSED }
        assertEquals(0.0, shaft.x2 - shaft.x1, 1e-9)
        assertEquals(12.0, shaft.y2 - shaft.y1, 1e-9)
    }

    @Test fun `motion blocks localization even for late captures but retains tip angles and advancing odometry`() {
        var now = 100.0
        val camera = mock(SnapScriptVision::class.java)
        val vision = TeleOpVision(camera) { now }
        fun sample(time: Double, capture: Double, x: Double, cameraX: Double) {
            now = time
            val packet = SnapScriptPacket(Vec3(0.0, 0.0, 0.0), RobotPose(cameraX, 0.0, 0.0), 0.4, 0.7, capture, false)
            `when`(camera.read()).thenReturn(SnapVisionFrame(packet, capture, 2.0, now))
            vision.update(Pose(x, 0.0, 0.0), now, projectForAim = true)
        }
        sample(100.0, 100.0, 0.0, 0.0)
        assertNotNull(vision.poseForAim)
        vision.pauseLocalization(100)
        sample(150.0, 145.0, 1.0, 0.2)
        assertTrue(vision.localizationPaused)
        assertNull(vision.poseForAim)
        assertEquals(0.0254, vision.fusedFieldPose.xMeters, 1e-9)
        assertEquals(0.4, vision.frame.packet?.redAngle)
        assertEquals(0.7, vision.frame.packet?.blueAngle)
        sample(220.0, 190.0, 2.0, 0.2)
        assertNull(vision.poseForAim)
        assertEquals(0.0508, vision.fusedFieldPose.xMeters, 1e-9)
        sample(225.0, 201.0, 2.0, 0.2)
        assertNull(vision.poseForAim)
        sample(230.0, 223.0, 2.0, 0.2)
        assertFalse(vision.localizationPaused)
        assertNotNull(vision.poseForAim)
        assertTrue(vision.fusedFieldPose.xMeters > 0.0508)
        vision.pauseLocalization(500)
        sample(510.0, 250.0, 2.0, 0.2)
        assertNull(vision.frame.packet)
        sample(515.0, 520.0, 2.0, 0.2)
        assertNull(vision.frame.packet)
    }
}
