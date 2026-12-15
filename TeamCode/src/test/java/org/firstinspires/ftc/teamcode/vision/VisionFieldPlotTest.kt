package org.firstinspires.ftc.teamcode.vision

import com.bylazar.field.Circle
import com.bylazar.field.FieldManager
import com.bylazar.field.Line
import org.junit.Assert.*
import org.junit.Test

class VisionFieldPlotTest {
    @Test fun straightTrailKeepsFullHistoryWithFewerCanvasItems() {
        val field = FieldManager()
        val plot = VisionFieldPlot(field)
        // Append at telemetry cadence even when the canvas is still waiting to send.
        repeat(200) {
            if (it == 199) field.lastUpdate = 0
            else field.lastUpdate = System.currentTimeMillis()
            val pose = RobotPose(it * .0254, 0.0, 0.0)
            plot.draw(pose, SnapVisionFrame(), pose)
        }
        val lines = field.lastCanvas.items.filterIsInstance<Line>()
            .filter { it.style.outlineFill == VisionFieldPlot.ODOMETRY && it.style.outlineWidth == .4 }
        assertTrue(lines.size <= 23)
        assertEquals(20.0, lines.first().x1, 1e-9)
        assertEquals(199.0, lines.last().x2, 1e-9)
        lines.zipWithNext().forEach { (first, second) -> assertEquals(first.x2, second.x1, 0.0) }
    }

    @Test fun compressedTrailStillVisitsCornersAndReversals() {
        val field = FieldManager()
        val plot = VisionFieldPlot(field)
        val points = listOf(0 to 0, 1 to 0, 2 to 0, 2 to 1, 2 to 2, 2 to 1, 2 to 0)
        points.forEach { (x, y) ->
            field.lastUpdate = 0
            val pose = RobotPose(x * .0254, y * .0254, 0.0)
            plot.draw(pose, SnapVisionFrame(), pose)
        }
        val lines = field.lastCanvas.items.filterIsInstance<Line>()
            .filter { it.style.outlineFill == VisionFieldPlot.ODOMETRY && it.style.outlineWidth == .4 }
        assertEquals(listOf(2.0 to 0.0, 2.0 to 2.0, 2.0 to 0.0), lines.map { it.x2 to it.y2 })
    }

    @Test fun independentlyPlotsAllThreePosesAndRemovesStaleVisionMarker() {
        val field=FieldManager()
        val plot=VisionFieldPlot(field)
        val packet=SnapScriptPacket(Vec3(0.0,0.0,.4),RobotPose(.254,0.0,0.0),null,0.0,1.0,false)
        plot.draw(RobotPose(0.0,0.0,0.0),SnapVisionFrame(packet=packet),RobotPose(.127,0.0,0.0))
        val markers=field.lastCanvas.items.filterIsInstance<Circle>().associateBy { it.style.outlineFill }
        assertEquals(0.0,markers[VisionFieldPlot.ODOMETRY]!!.x,1e-9)
        assertEquals(10.0,markers[VisionFieldPlot.LIMELIGHT]!!.x,1e-9)
        assertEquals(5.0,markers[VisionFieldPlot.FUSED]!!.x,1e-9)
        field.lastUpdate=0
        plot.draw(RobotPose(0.0,0.0,0.0),SnapVisionFrame(),RobotPose(0.0,0.0,0.0))
        assertFalse(field.lastCanvas.items.filterIsInstance<Circle>().any { it.style.outlineFill==VisionFieldPlot.LIMELIGHT })
        repeat(300) {
            field.lastUpdate=0
            plot.draw(RobotPose(it*.01,0.0,0.0),SnapVisionFrame(packet=packet.copy(cameraEntryMillis=it+2.0)),RobotPose(0.0,0.0,0.0))
        }
        assertTrue(field.lastCanvas.items.size<560)
    }
}
