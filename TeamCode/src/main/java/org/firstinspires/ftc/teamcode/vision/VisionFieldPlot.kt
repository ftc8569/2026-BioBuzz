package org.firstinspires.ftc.teamcode.vision

import com.bylazar.field.FieldManager
import com.bylazar.field.FieldPresetParams
import com.bylazar.field.Line
import kotlin.math.cos
import kotlin.math.sin

/** Append bounded trails at telemetry cadence, even between canvas refreshes. */
class VisionFieldPlot(private val field: FieldManager, private val maxSamples: Int = 180) {
    companion object {
        const val ODOMETRY = "#00bfff"
        const val LIMELIGHT = "#ff00ff"
        const val FUSED = "#00ff66"
        private const val MAX_INTERVALS = 8
        private const val TOLERANCE = .1 * METERS_PER_INCH
    }

    private val odometry = Trail(ODOMETRY)
    private val limelight = Trail(LIMELIGHT)
    private val fused = Trail(FUSED)
    private var lastEntry = Double.NaN

    fun clear() {
        odometry.clear()
        limelight.clear()
        fused.clear()
        lastEntry = Double.NaN
    }

    fun draw(odom: RobotPose, vision: SnapVisionFrame, estimate: RobotPose) {
        odometry.add(odom)
        fused.add(estimate)
        val packet = vision.packet
        if (packet != null && packet.cameraEntryMillis != lastEntry) {
            limelight.add(packet.robot)
            lastEntry = packet.cameraEntryMillis
        }
        if (!field.shouldUpdateCanvas) return
        grid()
        odometry.draw()
        limelight.draw()
        fused.draw()
        marker(odom, ODOMETRY, 3.5)
        if (packet != null) marker(packet.robot, LIMELIGHT, 2.5)
        marker(estimate, FUSED, 1.5)
        field.update()
    }

    private fun grid() {
        field.canvas.bgID = null
        field.setOffsets(FieldPresetParams(name = "BIOBUZZ field center", reverseXY = false))
        field.setStyle("transparent", "#777777", .3)
        fun segment(x: Double, y: Double, endX: Double, endY: Double) {
            field.moveCursor(x, y)
            field.line(endX, endY)
        }
        segment(-72.0, -72.0, 72.0, -72.0)
        segment(72.0, -72.0, 72.0, 72.0)
        segment(72.0, 72.0, -72.0, 72.0)
        segment(-72.0, 72.0, -72.0, -72.0)
        segment(-72.0, 0.0, 72.0, 0.0)
        segment(0.0, -72.0, 0.0, 72.0)
    }

    private inner class Trail(private val color: String) {
        // Kotlin's deque supports indexed reads without copying all points per refresh.
        private val points = ArrayDeque<RobotPose>(maxSamples)

        fun clear() = points.clear()

        fun add(pose: RobotPose) {
            if (points.size == maxSamples) points.removeFirst()
            points.addLast(pose)
        }

        fun draw() {
            if (points.size < 2) return
            field.setStyle("transparent", color, .4)
            val style = field.currentStyle
            var first = 0
            while (first < points.lastIndex) {
                var last = minOf(points.lastIndex, first + MAX_INTERVALS)
                while (last > first + 1 && !fits(first, last)) last--
                val a = points[first]
                val b = points[last]
                if (a.xMeters != b.xMeters || a.yMeters != b.yMeters) {
                    field.canvas.items.add(Line(
                        a.xMeters / METERS_PER_INCH, a.yMeters / METERS_PER_INCH,
                        b.xMeters / METERS_PER_INCH, b.yMeters / METERS_PER_INCH, style
                    ))
                }
                first = last
            }
        }

        private fun fits(first: Int, last: Int): Boolean {
            val a = points[first]
            val b = points[last]
            val dx = b.xMeters - a.xMeters
            val dy = b.yMeters - a.yMeters
            val length = dx * dx + dy * dy
            for (i in first + 1 until last) {
                val x = points[i].xMeters - a.xMeters
                val y = points[i].yMeters - a.yMeters
                // Distance to a finite segment preserves reversals along a straight line.
                val t = if (length == 0.0) 0.0 else ((dx * x + dy * y) / length).coerceIn(0.0, 1.0)
                val ex = x - t * dx
                val ey = y - t * dy
                if (ex * ex + ey * ey > TOLERANCE * TOLERANCE) return false
            }
            return true
        }
    }

    private fun marker(pose: RobotPose, color: String, radius: Double) {
        val x = pose.xMeters / METERS_PER_INCH
        val y = pose.yMeters / METERS_PER_INCH
        field.setStyle("transparent", color, .6)
        field.moveCursor(x, y)
        field.circle(radius)
        val c = cos(pose.headingRadians)
        val s = sin(pose.headingRadians)
        if (color == FUSED) {
            // A longer arrow distinguishes intake-forward from overlaid sensor rays.
            field.line(x + 12 * c, y + 12 * s)
            for (side in listOf(-2.0, 2.0)) {
                field.moveCursor(x + 12 * c, y + 12 * s)
                field.line(x + 9 * c - side * s, y + 9 * s + side * c)
            }
        } else field.line(x + 8 * c, y + 8 * s)
    }
}
