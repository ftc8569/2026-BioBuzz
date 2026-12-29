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
import java.io.DataInputStream
import java.net.Socket

/** The test stream to the laptop, and the detector's bright-side check that the stream was used to tune. */
class AutoDogStreamTest {
    companion object {
        @BeforeClass
        @JvmStatic
        fun loadOpenCv() = nu.pattern.OpenCV.loadLocally()
    }

    @Test fun `shutdown releases a blocked stream even when the client never reads`() {
        val writing = java.util.concurrent.CountDownLatch(1)
        AutoDogStream(0) { writing.countDown(); "x".repeat(8 shl 20) }.use { stream ->
            Socket("127.0.0.1", stream.port).use {
                assertTrue(writing.await(2, java.util.concurrent.TimeUnit.SECONDS))
                stream.close()
                assertTrue(stream.awaitStopped(2000))
            }
        }
    }

    private fun read(input: DataInputStream): Pair<Char, ByteArray> {
        val kind = input.readByte().toInt().toChar()
        val payload = ByteArray(input.readInt())
        input.readFully(payload)
        return kind to payload
    }

    @Test
    fun `a laptop gets the meta, then ticks and frames in order`() {
        AutoDogStream(0) { "{\"source\":\"robot\"}" }.use { stream ->
            stream.sendTick("{\"n\":0}") // nobody is connected: dropped without blocking
            Socket("127.0.0.1", stream.port).use { socket ->
                socket.soTimeout = 5000
                val input = DataInputStream(socket.getInputStream())
                val (kind, meta) = read(input)
                assertEquals('M', kind)
                assertEquals("{\"source\":\"robot\"}", String(meta))
                val deadline = System.nanoTime() + 2_000_000_000L
                while (!stream.connected && System.nanoTime() < deadline) Thread.sleep(5)
                assertTrue(stream.connected)
                stream.sendTick("{\"n\":7}")
                stream.sendFrame(7, byteArrayOf(1, 2, 3))
                val (k1, tick) = read(input)
                assertEquals('T', k1)
                assertEquals("{\"n\":7}", String(tick))
                val (k2, frame) = read(input)
                assertEquals('F', k2)
                assertEquals(listOf<Byte>(0, 0, 0, 7, 1, 2, 3), frame.toList())
            }
        }
    }

    @Test
    fun `a tick is JSON with the fields of a laptop run log`() {
        val tracker = BallTracker(CameraIntrinsics.GLOBAL_SHUTTER_720P, CameraMount())
        val frame = FrameBalls(
            12, 3.5, true, 0.021, 6.0, listOf(PixelDetection(640.0, 500.0, 'Y')),
            listOf(Blob(640.0, 500.0, 22.0, 'Y', 0.9, 1500.0)))
        val ball = MapBall(4, 9, 1.25, 2.5, 0.0, 0.0, 'Y', 3.5)
        val aim = Aim(1.25, 2.5, 0.8, "ball", 4, 1, 'Y', listOf(4))
        val json = StreamJson.tick(
            frame, TrackerPose(1.0, 2.0, 0.1), null, tracker, listOf(ball), aim, ChaseMode.POLLEN_GROUP, "CHASE",
            DrivePower(0.3, -0.1, 0.05), 58.0)
        assertTrue(json, json.startsWith("{\"n\":12,\"t\":3.5000,\"pose\":[1.0000,2.0000,0.1000]"))
        assertTrue(json, json.contains("\"dets\":[[640.0,500.0,\"Y\",22.0]]"))
        assertTrue(json, json.contains("\"mode\":\"pollen_group\""))
        assertTrue(json, json.contains("\"balls\":[{\"id\":4,\"x\":1.2500,\"y\":2.5000,\"color\":\"Y\",\"live\":true}]"))
        assertTrue(json, json.contains("\"aim\":{\"kind\":\"ball\",\"x\":1.2500,\"y\":2.5000,\"dist\":0.800,\"ball\":4,\"count\":1,\"color\":\"Y\",\"members\":[4]}"))
        assertTrue(json, json.contains("\"drive\":\"CHASE\",\"cmd\":[0.300,-0.100,0.050]"))
        assertEquals(json.count { it == '{' }, json.count { it == '}' })
        assertEquals(json.count { it == '[' }, json.count { it == ']' })
        val meta = StreamJson.meta(CameraIntrinsics.GLOBAL_SHUTTER_720P, CameraMount(), false, AutoDogVision, AutoDogTuning)
        assertTrue(meta, meta.contains("\"intrinsics\":{\"fx\":393.0838") && meta.contains("\"pitch_rad\":"))
        assertEquals(meta.count { it == '{' }, meta.count { it == '}' })
    }

    @Test
    fun `a dull blob of the right hue is not a ball, and a ball in half shadow is`() {
        // RGBA. Wood: the yellow hue, but nowhere bright. The ball: one bright side, one dark side.
        val img = Mat(720, 1280, CvType.CV_8UC4, Scalar(110.0, 110.0, 110.0, 255.0))
        Imgproc.circle(img, Point(300.0, 400.0), 30, Scalar(150.0, 133.0, 50.0, 255.0), -1)
        Imgproc.circle(img, Point(800.0, 400.0), 30, Scalar(140.0, 124.0, 40.0, 255.0), -1)
        Imgproc.ellipse(
            img, Point(800.0, 400.0), org.opencv.core.Size(30.0, 30.0), 0.0, 180.0, 360.0,
            Scalar(240.0, 205.0, 40.0, 255.0), -1)
        val blobs = BallDetector().detect(img)
        assertEquals(blobs.joinToString { "${it.color}@${it.u},${it.v}" }, 1, blobs.size)
        assertEquals(800.0, blobs[0].u, 2.0)
        val saved = AutoDogVision.yellowPeakVMin
        try {
            AutoDogVision.yellowPeakVMin = 0
            assertEquals(2, BallDetector().detect(img).size)
        } finally {
            AutoDogVision.yellowPeakVMin = saved
        }
    }

    @Test
    fun `a ball in daylight is found by its saturation, and wood of the same hue is not`() {
        // RGBA, both hue 22 on the OpenCV scale. The ball: saturation 225. The wood: 120.
        val img = Mat(720, 1280, CvType.CV_8UC4, Scalar(110.0, 110.0, 110.0, 255.0))
        Imgproc.circle(img, Point(300.0, 400.0), 30, Scalar(230.0, 176.0, 27.0, 255.0), -1)
        Imgproc.circle(img, Point(800.0, 400.0), 30, Scalar(230.0, 201.0, 122.0, 255.0), -1)
        val blobs = BallDetector().detect(img)
        assertEquals(blobs.joinToString { "${it.color}@${it.u},${it.v}" }, 1, blobs.size)
        assertEquals(300.0, blobs[0].u, 2.0)
        val saved = AutoDogVision.yellowSatHMin
        try {
            AutoDogVision.yellowSatHMin = AutoDogVision.yellowHMin
            assertEquals(0, BallDetector().detect(img).size)
        } finally {
            AutoDogVision.yellowSatHMin = saved
        }
    }

    @Test
    fun `touching balls are one clump and a strip of tape is not`() {
        val yellow = Scalar(240.0, 200.0, 30.0, 255.0)
        val img = Mat(720, 1280, CvType.CV_8UC4, Scalar(70.0, 70.0, 70.0, 255.0))
        Imgproc.circle(img, Point(300.0, 400.0), 20, yellow, -1)
        Imgproc.circle(img, Point(334.0, 400.0), 20, yellow, -1)
        Imgproc.rectangle(img, Point(600.0, 300.0), Point(900.0, 320.0), yellow, -1)
        val blobs = BallDetector().detect(img)
        assertEquals(1, blobs.size)
        assertTrue(blobs[0].clump)
        assertEquals(317.0, blobs[0].u, 2.0)
        assertEquals(400.0, blobs[0].v, 2.0)
        val saved = AutoDogVision.clumpColors
        try {
            AutoDogVision.clumpColors = ""
            assertEquals(0, BallDetector().detect(img).size)
        } finally {
            AutoDogVision.clumpColors = saved
        }
    }

    @Test
    fun `the vision processor encodes a frame for the stream only when asked`() {
        val img = Mat(720, 1280, CvType.CV_8UC4, Scalar(110.0, 110.0, 110.0, 255.0))
        val processor = BallVisionProcessor()
        processor.init(1280, 720, null)
        assertEquals(null, (processor.processFrame(img, System.nanoTime()) as FrameBalls).jpeg)
        processor.jpegEveryS = 0.25
        val jpeg = (processor.processFrame(img, System.nanoTime()) as FrameBalls).jpeg
        assertTrue(jpeg != null && jpeg.size > 1000 && jpeg[0] == 0xFF.toByte() && jpeg[1] == 0xD8.toByte())
        assertEquals("the next frame comes too soon", null, (processor.processFrame(img, System.nanoTime()) as FrameBalls).jpeg)
    }

    @Test
    fun `JPEG schedule checks elapsed time before clamping an accepted frame quality`() {
        val schedule = FrameMath.JpegSchedule()
        assertEquals(null, schedule.qualityAt(100_000_000L, 0.25, 80))
        assertEquals(100, schedule.qualityAt(250_000_000L, 0.25, 120))
        assertEquals(null, schedule.qualityAt(500_000_000L, Double.NaN, 80))
        assertEquals(null, schedule.qualityAt(500_000_000L, 0.0, 80))
        assertEquals(10, schedule.qualityAt(500_000_000L, 0.25, 5))
    }
}
