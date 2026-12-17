package org.firstinspires.ftc.teamcode.autodog

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.BeforeClass
import org.junit.Test
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.Point
import org.opencv.core.Scalar
import org.opencv.imgproc.Imgproc

/**
 * Runs the real detector on drawn frames, using desktop OpenCV (org.openpnp:opencv).
 * Frames are RGBA, which is what VisionPortal hands a processor on the robot.
 */
class BallDetectorTest {
    companion object {
        @BeforeClass
        @JvmStatic
        fun loadOpenCv() = nu.pattern.OpenCV.loadLocally()

        // RGBA
        val GREY = Scalar(110.0, 110.0, 110.0, 255.0)
        val YELLOW = Scalar(240.0, 210.0, 30.0, 255.0)
        val RED = Scalar(210.0, 40.0, 40.0, 255.0)
        val BLUE = Scalar(30.0, 70.0, 200.0, 255.0)
        val GREEN = Scalar(40.0, 190.0, 60.0, 255.0)
    }

    private fun frame(draw: (Mat) -> Unit): Mat =
        Mat(720, 1280, CvType.CV_8UC4, GREY).also(draw)

    private fun ball(img: Mat, u: Int, v: Int, r: Int, color: Scalar) =
        Imgproc.circle(img, Point(u.toDouble(), v.toDouble()), r, color, -1)

    @Test
    fun `finds each ball color at its center`() {
        val img = frame {
            ball(it, 300, 400, 30, YELLOW)
            ball(it, 640, 500, 40, RED)
            ball(it, 1000, 300, 25, BLUE)
        }
        val blobs = BallDetector().detect(img).sortedBy { it.u }
        assertEquals(listOf('Y', 'R', 'B'), blobs.map { it.color })
        val expected = listOf(Triple(300.0, 400.0, 30.0), Triple(640.0, 500.0, 40.0), Triple(1000.0, 300.0, 25.0))
        for ((blob, want) in blobs.zip(expected)) {
            assertEquals(want.first, blob.u, 1.5)
            assertEquals(want.second, blob.v, 1.5)
            assertEquals(want.third, blob.radius, 2.0)
            assertTrue("fill ${blob.fill}", blob.fill > 0.85)
        }
    }

    @Test
    fun `ignores tape strips, other colors and specks`() {
        val img = frame {
            // alliance tape: long red and blue strips
            Imgproc.rectangle(it, Point(100.0, 600.0), Point(900.0, 612.0), RED, -1)
            Imgproc.rectangle(it, Point(50.0, 100.0), Point(60.0, 500.0), BLUE, -1)
            ball(it, 700, 300, 30, GREEN)
            ball(it, 400, 200, 2, YELLOW) // 2 px speck
        }
        assertEquals(emptyList<Char>(), BallDetector().detect(img).map { it.color })
    }

    @Test
    fun `sees a far ball only a few pixels across`() {
        // POLLEN 3 m away is about 9 px across at 1280x720
        val img = frame { ball(it, 640, 200, 5, YELLOW) }
        val blobs = BallDetector().detect(img)
        assertEquals(1, blobs.size)
        assertEquals(640.0, blobs[0].u, 1.5)
        assertEquals(200.0, blobs[0].v, 1.5)
    }

    @Test
    fun `shrunk detection reports full-resolution pixels`() {
        val img = frame { ball(it, 900, 500, 40, BLUE) }
        val saved = AutoDogVision.shrink
        try {
            AutoDogVision.shrink = 2
            val blob = BallDetector().detect(img).single()
            assertEquals(900.0, blob.u, 2.0)
            assertEquals(500.0, blob.v, 2.0)
            assertEquals(40.0, blob.radius, 3.0)
        } finally {
            AutoDogVision.shrink = saved
        }
    }

    @Test
    fun `a three-channel RGB frame works too`() {
        val img = Mat(720, 1280, CvType.CV_8UC3, Scalar(110.0, 110.0, 110.0))
        Imgproc.circle(img, Point(640.0, 360.0), 30, Scalar(210.0, 40.0, 40.0), -1)
        assertEquals(listOf('R'), BallDetector().detect(img).map { it.color })
    }

    /** Camera frame of balls on the floor, drawn through the same camera model the tracker inverts. */
    private fun scene(camera: Projector, balls: List<Triple<Double, Double, Char>>, cfg: TrackerConfig): Mat = frame {
        for ((bx, by, color) in balls) {
            val r = cfg.ballRadii.getValue(color)
            val px = camera.fieldToPixel(bx, by, r)!!
            val edge = camera.fieldToPixel(bx, by, 2 * r)!! // top of the ball
            val radiusPx = Math.round(Math.hypot(px[0] - edge[0], px[1] - edge[1])).toInt()
            val paint = when (color) { 'Y' -> YELLOW; 'R' -> RED; else -> BLUE }
            ball(it, Math.round(px[0]).toInt(), Math.round(px[1]).toInt(), radiusPx, paint)
        }
    }

    @Test
    fun `camera frame to chase target, upright and upside down`() {
        val intrinsics = CameraIntrinsics.GLOBAL_SHUTTER_720P
        val mount = AutoDogTuning.mount()
        val cfg = TrackerConfig.biobuzz()
        val pose = TrackerPose(1.0, 1.2, 0.4)
        val balls = listOf(Triple(1.9, 1.9, 'Y'), Triple(2.6, 1.4, 'R'), Triple(2.2, 2.9, 'B'))
        val camera = Projector(intrinsics, mount, 0.0, 10.0).apply { setPose(pose.x, pose.y, pose.theta) }
        val upright = scene(camera, balls, cfg)
        val flipped = Mat().also { org.opencv.core.Core.rotate(upright, it, org.opencv.core.Core.ROTATE_180) }

        for (upsideDown in listOf(false, true)) {
            val detector = BallDetector()
            val tracker = BallTracker(intrinsics, mount, cfg)
            var t = 3.0
            repeat(4) {
                val blobs = detector.detect(if (upsideDown) flipped else upright)
                val detections = blobs.map {
                    if (upsideDown) {
                        val (u, v) = FrameMath.rotated180(it.u, it.v, 1280, 720)
                        PixelDetection(u, v, it.color)
                    } else {
                        PixelDetection(it.u, it.v, it.color)
                    }
                }
                tracker.tick(t, detections, pose)
                t += 0.033
            }
            val where = if (upsideDown) "upside down" else "upright"
            assertEquals("$where: confirmed tracks", 3, tracker.confirmedTracks().size)
            for ((bx, by, color) in balls) {
                val track = tracker.confirmedTracks().minByOrNull { Math.hypot(it.x[0] - bx, it.x[1] - by) }!!
                assertEquals("$where $color x", bx, track.x[0], 0.04)
                assertEquals("$where $color y", by, track.x[1], 0.04)
                assertEquals(color, tracker.colorOf(track.id))
            }
            val target = tracker.target(t, pose)!!
            assertEquals("$where: nearest ball is the POLLEN", 'Y', target.color)
        }
    }

    @Test
    fun `a ball cut by the image edge keeps its center and size`() {
        val img = Mat(720, 1280, CvType.CV_8UC4, GREY)
        Imgproc.circle(img, Point(600.0, 760.0), 120, YELLOW, -1) // two thirds below the bottom edge
        Imgproc.circle(img, Point(-50.0, 300.0), 100, YELLOW, -1) // three quarters left of the left edge
        Imgproc.circle(img, Point(1000.0, 300.0), 60, YELLOW, -1) // all in view
        val blobs = BallDetector().detect(img).sortedBy { it.u }
        assertEquals(blobs.joinToString { "${it.color}@${it.u},${it.v} r${it.radius}" }, 3, blobs.size)
        val (left, bottom, whole) = blobs
        assertEquals(600.0, bottom.u, 6.0); assertEquals(760.0, bottom.v, 6.0); assertEquals(120.0, bottom.radius, 6.0)
        assertEquals(-50.0, left.u, 8.0); assertEquals(300.0, left.v, 6.0); assertEquals(100.0, left.radius, 8.0)
        assertEquals(1000.0, whole.u, 3.0); assertEquals(60.0, whole.radius, 3.0)
        val saved = AutoDogVision.fitCutBalls
        try {
            AutoDogVision.fitCutBalls = false
            val old = BallDetector().detect(img).minByOrNull { Math.abs(it.u - 600.0) }!!
            assertTrue("without the fit the center is in the visible cap", Math.abs(old.v - 760.0) > 40)
        } finally {
            AutoDogVision.fitCutBalls = saved
        }
    }

    @Test
    fun `the circle fit finds a circle from an arc and refuses a straight edge`() {
        val xs = DoubleArray(40) { 300 + 80 * Math.cos(Math.PI + it * Math.PI / 39) }
        val ys = DoubleArray(40) { 100 + 80 * Math.sin(Math.PI + it * Math.PI / 39) } // v = 20..100
        // Shift it so that the arc's ends are at the bottom edge of a 400 x 100 image.
        val c = CutBall.fit(xs, DoubleArray(40) { ys[it] - 1.0 }, 400, 100, 80.0)!!
        assertEquals(300.0, c[0], 1.0); assertEquals(99.0, c[1], 1.0); assertEquals(80.0, c[2], 1.0)
        val line = CutBall.fit(DoubleArray(40) { 100.0 + it }, DoubleArray(40) { 50.0 + (it % 2) }, 400, 100, 20.0)
        assertEquals(null, line)
    }

    @Test
    fun `balls stacked in a flower are marked and a ball behind another is not`() {
        val img = Mat(720, 1280, CvType.CV_8UC4, GREY)
        for (v in listOf(200.0, 264.0, 328.0)) Imgproc.circle(img, Point(300.0, v), 30, YELLOW, -1)
        Imgproc.rectangle(img, Point(250.0, 230.0), Point(350.0, 233.0), GREY, -1) // the FLOWER's rings
        Imgproc.rectangle(img, Point(250.0, 294.0), Point(350.0, 297.0), GREY, -1)
        Imgproc.circle(img, Point(700.0, 400.0), 30, YELLOW, -1)
        Imgproc.circle(img, Point(772.0, 390.0), 27, YELLOW, -1)
        val blobs = BallDetector().detect(img).sortedBy { it.u * 1000 + it.v }
        assertEquals(blobs.joinToString { "${it.u},${it.v}" }, 5, blobs.size)
        assertEquals(listOf(true, true, true, false, false), blobs.map { it.stacked })
    }

    @Test
    fun `a ball under a merged stack is part of the stack`() {
        val img = Mat(720, 1280, CvType.CV_8UC4, GREY)
        for (v in listOf(100.0, 150.0, 200.0, 250.0)) Imgproc.circle(img, Point(300.0, v), 28, YELLOW, -1)
        Imgproc.circle(img, Point(304.0, 315.0), 26, YELLOW, -1) // the bottom ball, apart from them
        Imgproc.rectangle(img, Point(250.0, 282.0), Point(360.0, 286.0), GREY, -1)
        Imgproc.circle(img, Point(250.0, 450.0), 40, YELLOW, -1) // on the floor in front
        val detector = BallDetector()
        val blobs = detector.detect(img).sortedBy { it.v }
        assertEquals(blobs.joinToString { "${it.u},${it.v}" }, 2, blobs.size)
        assertEquals(listOf(true, false), blobs.map { it.stacked })
        assertEquals(1, detector.stacks.size)
        assertTrue(detector.stacks[0].h > 3 * detector.stacks[0].w)
    }
}
