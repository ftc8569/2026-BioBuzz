package org.firstinspires.ftc.teamcode.teleop.vision

import org.firstinspires.ftc.teamcode.sim.SimAlliance
import org.firstinspires.ftc.teamcode.sim.SimField
import org.firstinspires.ftc.teamcode.vision.*
import org.junit.Assert.*
import org.junit.Test

class HiveAutoAimTest {
    private fun packet(red: Double?=0.0, blue: Double?=0.0) = SnapScriptPacket(
        Vec3(0.0,-1.0,.4),RobotPose(0.0,-1.0,0.0),red,blue,100.0,false)

    @Test fun buttonsToggleOnceAndManualRotationCancels() {
        val aim=HiveAutoAim()
        aim.buttons(true,false,0.0)
        assertTrue(aim.enabled); assertEquals(HiveColor.BLUE,aim.color)
        aim.buttons(true,true,0.0)
        assertTrue(aim.enabled); assertEquals(HiveColor.RED,aim.color)
        aim.buttons(false,true,0.0)
        assertEquals(HiveColor.RED,aim.color)
        aim.buttons(false,false,.2)
        assertFalse(aim.enabled)
    }

    @Test fun frontLipMatchesRaisedOpeningAtBothStops() {
        for (color in HiveColor.entries) {
            val alliance = if (color == HiveColor.RED) SimAlliance.RED else SimAlliance.BLUE
            val start = SimField.startSide(alliance)
            val tipped = if (color == HiveColor.RED) Math.PI / 3 else -Math.PI / 3
            for ((angle, side) in listOf(0.0 to start, tipped to -start)) {
                val lip = checkNotNull(HiveAutoAim.upperLip(color, angle))
                assertEquals(side == SimField.AUDIENCE, lip.audienceSide)
                assertEquals(SimField.hiveX(alliance) - SimField.CENTER, lip.point.x / .0254, 1e-8)
                assertEquals(SimField.lipY(side, true) - SimField.CENTER, lip.point.y / .0254, 1e-8)
                assertEquals(SimField.lipZ(true), lip.point.z / .0254, 1e-8)
            }
            assertNull(HiveAutoAim.upperLip(color, tipped / 2))
        }
    }

    @Test fun targetFollowsUpperCellWhenHiveTips() {
        val a=HiveAutoAim.upperCell(HiveColor.BLUE,0.0)!!
        val b=HiveAutoAim.upperCell(HiveColor.BLUE,-Math.PI/3)!!
        assertTrue(a.point.y*b.point.y<0)
        assertNotEquals(a.audienceSide,b.audienceSide)
        assertNull(HiveAutoAim.upperCell(HiveColor.BLUE,-Math.PI/6))
    }

    @Test fun cellCentersMatchMeanTagPositionsAcrossBothHiveRotations() {
        for (color in HiveColor.entries) {
            val red = color == HiveColor.RED
            val audienceId = if (red) 34 else 38
            val oppositeId = if (red) 30 else 42
            for (step in 0..13) {
                val angle = step * if (red) 0.1 else -0.1
                val (audience, opposite) = HiveFieldModel.cellCenters(red, angle)
                for ((start, center) in listOf(audienceId to audience, oppositeId to opposite)) {
                    val tags = (start..start + 3).map { HiveFieldModel.tagPose(it, angle)!!.p }
                    assertEquals(tags.map { it.x }.average(), center.x, 1e-12)
                    assertEquals(tags.map { it.y }.average(), center.y, 1e-12)
                    assertEquals(tags.map { it.z }.average(), center.z, 1e-12)
                }
            }
        }
    }

    @Test fun staleOrMissingSelectedHiveDoesNotRequestRotation() {
        val aim=HiveAutoAim(); aim.buttons(true,false,0.0)
        assertNull(aim.request(null,RobotPose(0.0,-1.0,0.0),0.0).targetHeading)
        assertNull(aim.request(packet(blue=null),RobotPose(0.0,-1.0,0.0),0.0).targetHeading)
        assertTrue(aim.enabled)
    }

    @Test fun absoluteFieldBearingBecomesAnOdometryRelativeHeading() {
        val aim=HiveAutoAim();aim.buttons(true,false,0.0)
        val fieldRobot=RobotPose(.3,-1.0,Math.PI/2)
        val request=aim.request(packet(),fieldRobot,0.0)
        val target=request.target!!
        val bearing=kotlin.math.atan2(target.point.y-fieldRobot.yMeters,target.point.x-fieldRobot.xMeters)
        val expected=kotlin.math.atan2(kotlin.math.sin(bearing-fieldRobot.headingRadians),kotlin.math.cos(bearing-fieldRobot.headingRadians))
        assertEquals(expected,request.targetHeading!!,1e-9)
    }
}
