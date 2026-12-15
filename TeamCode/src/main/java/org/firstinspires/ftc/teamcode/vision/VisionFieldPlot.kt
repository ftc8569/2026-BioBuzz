package org.firstinspires.ftc.teamcode.vision

import com.bylazar.field.FieldManager
import com.bylazar.field.FieldPresetParams
import com.bylazar.field.Line
import kotlin.math.cos
import kotlin.math.sin

/** Bounded, independent field trails; caller updates at telemetry rate. Coordinates are inches. */
class VisionFieldPlot(private val field: FieldManager) {
    companion object {
        const val ODOMETRY = "#00bfff"
        const val LIMELIGHT = "#ff00ff"
        const val FUSED = "#00ff66"
        private const val MAX_TRAIL_SAMPLES = 180
        private const val MAX_SEGMENT_INTERVALS = 8
        private const val TRAIL_TOLERANCE_METERS = 0.1 * 0.0254
    }
    private val odometry = java.util.ArrayDeque<RobotPose>()
    private val limelight = java.util.ArrayDeque<RobotPose>()
    private val fused = java.util.ArrayDeque<RobotPose>()
    private var lastVisionFrame = Double.NaN
    fun clear() { odometry.clear(); limelight.clear(); fused.clear(); lastVisionFrame=Double.NaN }

    fun draw(odom: RobotPose, vision: SnapVisionFrame, estimate: RobotPose) {
        fun add(trail: java.util.ArrayDeque<RobotPose>, pose: RobotPose) {
            trail.addLast(pose)
            if (trail.size > MAX_TRAIL_SAMPLES) trail.removeFirst()
        }
        add(odometry,odom); add(fused,estimate)
        vision.packet?.let {
            if(it.cameraEntryMillis!=lastVisionFrame) { add(limelight,it.robot); lastVisionFrame=it.cameraEntryMillis }
        }
        if (!field.shouldUpdateCanvas) return
        field.canvas.bgID=null // Avoid an unrelated season's default background.
        field.setOffsets(FieldPresetParams(name="BIOBUZZ field center", reverseXY=false))
        field.setStyle("transparent","#777777",.3)
        field.moveCursor(-72.0,-72.0); field.line(72.0,-72.0)
        field.moveCursor(72.0,-72.0); field.line(72.0,72.0)
        field.moveCursor(72.0,72.0); field.line(-72.0,72.0)
        field.moveCursor(-72.0,72.0); field.line(-72.0,-72.0)
        field.moveCursor(-72.0,0.0); field.line(72.0,0.0)
        field.moveCursor(0.0,-72.0); field.line(0.0,72.0)
        trail(odometry,ODOMETRY); trail(limelight,LIMELIGHT); trail(fused,FUSED)
        marker(odom,ODOMETRY,3.5)
        vision.packet?.let { marker(it.robot,LIMELIGHT,2.5) }
        marker(estimate,FUSED,1.5)
        field.update()
    }

    private fun trail(samples: java.util.ArrayDeque<RobotPose>, color: String) {
        if (samples.size < 2) return
        field.setStyle("transparent",color,.4)
        val style = field.currentStyle
        val points = samples.toTypedArray()
        var first = 0
        while (first < points.lastIndex) {
            // Limit the search window to bound CPU work on a jagged trail.
            var last = minOf(points.lastIndex, first + MAX_SEGMENT_INTERVALS)
            while (last > first + 1 && !fitsSegment(points, first, last)) last--
            val start = points[first]
            val end = points[last]
            if (start.xMeters != end.xMeters || start.yMeters != end.yMeters) {
                field.canvas.items.add(Line(start.xMeters / .0254, start.yMeters / .0254,
                    end.xMeters / .0254, end.yMeters / .0254, style))
            }
            first = last
        }
    }

    private fun fitsSegment(points: Array<RobotPose>, first: Int, last: Int): Boolean {
        val start = points[first]
        val end = points[last]
        val dx = end.xMeters - start.xMeters
        val dy = end.yMeters - start.yMeters
        val lengthSquared = dx * dx + dy * dy
        for (i in first + 1 until last) {
            val x = points[i].xMeters - start.xMeters
            val y = points[i].yMeters - start.yMeters
            // Measure distance to the finite segment so reversals stay visible.
            val t = if (lengthSquared == 0.0) 0.0 else ((dx * x + dy * y) / lengthSquared).coerceIn(0.0, 1.0)
            val ex = x - t * dx
            val ey = y - t * dy
            if (ex * ex + ey * ey > TRAIL_TOLERANCE_METERS * TRAIL_TOLERANCE_METERS) return false
        }
        return true
    }

    private fun marker(pose: RobotPose, color: String, radius: Double) {
        field.setStyle("transparent",color,.6)
        val x=pose.xMeters/.0254; val y=pose.yMeters/.0254
        field.moveCursor(x,y); field.circle(radius)
        field.line(x+8*cos(pose.headingRadians),y+8*sin(pose.headingRadians))
    }
}
