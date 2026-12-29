package org.firstinspires.ftc.teamcode.autodog

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.net.HttpURLConnection
import java.net.URL

/** The diagnostics web page server, on the laptop JVM with made-up providers. */
class AutoDogWebTest {
    private val jpeg = byteArrayOf(0xFF.toByte(), 0xD8.toByte(), 1, 2, 3, 0xFF.toByte(), 0xD9.toByte())

    private class Answer(val code: Int, val type: String, val body: ByteArray, val frameN: String?) {
        val text get() = String(body, Charsets.UTF_8)
    }

    private fun call(port: Int, path: String, post: String? = null): Answer {
        val c = URL("http://127.0.0.1:$port$path").openConnection() as HttpURLConnection
        c.connectTimeout = 2000
        c.readTimeout = 2000
        if (post != null) {
            c.requestMethod = "POST"
            c.doOutput = true
            c.outputStream.use { it.write(post.toByteArray()) }
        }
        val code = c.responseCode
        val body = (if (code < 400) c.inputStream else c.errorStream).use { it.readBytes() }
        return Answer(code, c.contentType ?: "", body, c.getHeaderField("X-Frame-N"))
    }

    private fun <T> served(frame: WebFrame? = WebFrame(42, jpeg), block: (Int) -> T): T =
        AutoDogWeb(0, { frame }, { "{\"tick\":null,\"n\":7}" }).use { block(it.port) }

    @Test
    fun `the page, the frame, the state and the thresholds are served`() = served { port ->
        val page = call(port, "/")
        assertEquals(200, page.code)
        assertTrue(page.type.startsWith("text/html"))
        assertTrue(page.text.contains("Auto Dog Diagnostics"))
        assertFalse("the robot's Wi-Fi has no internet: nothing may be loaded from outside",
            Regex("(src|href)\\s*=\\s*[\"']https?:").containsMatchIn(page.text))

        val frame = call(port, "/frame.jpg")
        assertEquals(200, frame.code)
        assertEquals("image/jpeg", frame.type)
        assertEquals("42", frame.frameN)
        assertArrayEquals(jpeg, frame.body)

        assertEquals("{\"tick\":null,\"n\":7}", call(port, "/state.json").text)

        val params = call(port, "/params.json").text
        assertTrue(params, params.contains("\"yellowHMin\":${AutoDogVision.yellowHMin}"))
        assertTrue(params, params.contains("\"clumpColors\":\"${AutoDogVision.clumpColors}\""))
        assertTrue(params, params.contains("\"fitCutBalls\":${AutoDogVision.fitCutBalls}"))
        assertEquals(404, call(port, "/nothing").code)
    }

    @Test
    fun `no frame yet is an error, not an empty picture`() = served(frame = null) { port ->
        assertEquals(503, call(port, "/frame.jpg").code)
    }

    @Test
    fun `set changes thresholds of every type and they read back`() {
        val v = AutoDogVision
        val saved = listOf(v.yellowHMin, v.minFill, v.dropStacked, v.clumpColors)
        try {
            served { port ->
                val a = call(port, "/set", "yellowHMin=19&minFill=0.6&dropStacked=false&clumpColors=YR")
                assertEquals(a.text, 200, a.code)
                assertEquals(19, v.yellowHMin)
                assertEquals(0.6, v.minFill, 1e-12)
                assertFalse(v.dropStacked)
                assertEquals("YR", v.clumpColors)
                assertTrue(a.text.contains("\"yellowHMin\":19"))
                assertTrue(call(port, "/params.json").text.contains("\"minFill\":0.6"))
                // The query works too, for a quick try from a browser's address bar.
                assertEquals(200, call(port, "/set?yellowHMin=20", "").code)
                assertEquals(20, v.yellowHMin)
            }
        } finally {
            v.yellowHMin = saved[0] as Int
            v.minFill = saved[1] as Double
            v.dropStacked = saved[2] as Boolean
            v.clumpColors = saved[3] as String
        }
    }

    @Test
    fun `a bad request changes nothing, not even its good values`() {
        val v = AutoDogVision
        val before = VisionParams.json()
        try {
            served { port ->
                val unknown = call(port, "/set", "yellowHMin=3&noSuchThing=1")
                assertEquals(400, unknown.code)
                assertTrue(unknown.text, unknown.text.contains("noSuchThing"))
                assertEquals(400, call(port, "/set", "yellowHMin=3&yellowHMax=abc").code)
                assertEquals(400, call(port, "/set", "blueSMin=1.5").code)
                assertEquals(400, call(port, "/set", "fitCutBalls=yes").code)
                assertEquals(400, call(port, "/set", "shrink=0").code)
                assertEquals(400, call(port, "/set", "redVMin=-4").code)
                assertEquals(400, call(port, "/set", "").code)
                // Only the detector thresholds: nothing that drives the robot.
                assertEquals(400, call(port, "/set", "maxForward=1.0").code)
                assertEquals(before, VisionParams.json())
            }
        } finally {
            VisionParams.set(mapOf("yellowHMin" to Regex("\"yellowHMin\":(\\d+)").find(before)!!.groupValues[1]))
        }
        assertEquals(before, VisionParams.json())
        assertEquals(24, v.yellowHMin)
    }

    @Test
    fun `the page has an exposure bar that also turns the lock on`() {
        assertTrue(AutoDogWebPage.HTML.contains("<input type=\"range\" id=\"expbar\""))
        assertTrue(AutoDogWebPage.HTML.contains("'camLock=true&camExposureMs='"))
    }

    @Test
    fun `the camera settings can be set, all or none, and nothing else of the tuning`() {
        val t = AutoDogTuning
        val saved = t.cameraLock()
        try {
            served { port ->
                val a = call(port, "/camera", "camLock=true&camExposureMs=12.5&camGain=20&camWhiteBalanceK=5000")
                assertEquals(a.text, 200, a.code)
                assertEquals("{\"camLock\":true,\"camExposureMs\":12.5,\"camGain\":20,\"camWhiteBalanceK\":5000}", a.text)
                assertEquals(CameraLockSettings(true, t.camSettleS, 12.5, 20, 5000), t.cameraLock())
                for (bad in listOf("camGain=5&camExposureMs=NaN", "camGain=5&camExposureMs=-1", "camGain=1.5",
                    "camGain=5&camLock=yes", "camGain=5&maxForward=1.0", "")) {
                    assertEquals(bad, 400, call(port, "/camera", bad).code)
                }
                assertEquals(a.text, call(port, "/camera.json").text)
                assertEquals("not among the thresholds", 400, call(port, "/set", "camGain=5").code)
            }
        } finally {
            t.camLock = saved.enabled
            t.camExposureMs = saved.exposureMs
            t.camGain = saved.gain
            t.camWhiteBalanceK = saved.whiteBalanceK
        }
    }

    @Test
    fun `the thresholds by name are exactly the detector's`() {
        val names = VisionParams.names()
        for (n in listOf("yellowHMin", "yellowHMax", "yellowSMin", "yellowVMin", "yellowSatHMin", "yellowSatSMin",
            "yellowPeakVMin", "redHLowMax", "redHHighMin", "redSMin", "redVMin", "redPeakVMin", "blueHMin",
            "blueHMax", "blueSMin", "blueVMin", "bluePeakVMin", "minAreaPx", "minFill", "shrink", "dropStacked")) {
            assertTrue("$n is missing from $names", n in names)
        }
        assertFalse("INSTANCE" in names)
    }

    @Test
    fun `the state has the frame's detections and the flower zones`() {
        val frame = FrameBalls(
            9, 1.0, true, 0.02, 3.0, listOf(PixelDetection(100.0, 200.0, 'Y', 30.0)),
            listOf(Blob(100.0, 200.0, 30.0, 'Y', 0.9, 2800.0)))
        assertEquals("[[100.0,200.0,\"Y\",30.0]]", WebJson.dets(frame))
        val state = WebJson.state("{\"m\":1}", null, 9, WebJson.dets(frame), 3.6576, FlowerZones.of(3.6576, 0.25), "ok", "init")
        assertTrue(state, state.startsWith("{\"meta\":{\"m\":1},\"tick\":null,\"frame\":{\"n\":9,\"dets\":[[100.0"))
        assertEquals(4, Regex("0\\.2500\\]").findAll(state).count())
        assertEquals(state.count { it == '{' }, state.count { it == '}' })
        assertEquals(state.count { it == '[' }, state.count { it == ']' })
    }

    /**
     * Not a check: serves the page on the laptop with a drawn camera frame run through the real
     * detector, tracker and target choice, so that the page and `python -m autodog.robotweb --rc
     * 127.0.0.1` can be tried without a robot. Runs only when AUTODOG_WEB_HOLD_S is set:
     *   AUTODOG_WEB_HOLD_S=120 ./gradlew :TeamCode:testDebugUnitTest --tests '*AutoDogWebTest*'
     */
    @Test
    fun `serve a made-up robot for a while when asked`() {
        val hold = System.getenv("AUTODOG_WEB_HOLD_S")?.toDoubleOrNull() ?: return
        nu.pattern.OpenCV.loadLocally()
        val intr = CameraIntrinsics.GLOBAL_SHUTTER_720P
        val mount = CameraMount(x = 0.15, y = 0.0, z = 0.28, pitchRad = Math.toRadians(28.0))
        val cfg = TrackerConfig.biobuzz()
        val tracker = BallTracker(intr, mount, cfg)
        val targeting = AutoDogTuning.targeting(cfg.fieldWidth)
        val ballMap = BallMap(targeting)
        val selector = Selector(targeting, ChaseMode.of("ball"))
        val pose = TrackerPose(1.0, 1.8, 0.0)
        val cam = Projector(intr, mount, cfg.ballRadius, 1e9)
        cam.setPose(pose.x, pose.y, pose.theta)
        val detector = BallDetector()
        val board = DiagnosticsBoard()
        val colors = mapOf('Y' to org.opencv.core.Scalar(240.0, 210.0, 30.0, 255.0),
            'R' to org.opencv.core.Scalar(210.0, 40.0, 40.0, 255.0), 'B' to org.opencv.core.Scalar(30.0, 70.0, 200.0, 255.0))
        val spots = listOf(Triple(1.7, 1.8, 'Y'), Triple(2.2, 2.3, 'Y'), Triple(2.4, 1.4, 'R'), Triple(1.9, 1.2, 'B'))
        AutoDogWeb(AutoDogWeb.DEFAULT_PORT, { board.frame }, { board.state }).use { web ->
            println("serving http://127.0.0.1:${web.port} for $hold s")
            val start = System.nanoTime()
            var seq = 0L
            while ((System.nanoTime() - start) / 1e9 < hold) {
                val t = (System.nanoTime() - start) / 1e9
                val img = org.opencv.core.Mat(720, 1280, org.opencv.core.CvType.CV_8UC4, org.opencv.core.Scalar(110.0, 110.0, 110.0, 255.0))
                for ((i, s3) in spots.withIndex()) {
                    val x = s3.first + 0.15 * Math.sin(t + i) // the balls drift a little, so the page changes
                    val px = cam.fieldToPixel(x, s3.second, cfg.ballRadius) ?: continue
                    val r = intr.fx * (cfg.ballRadii[s3.third] ?: cfg.ballRadius) / Math.hypot(x - pose.x - 0.15, s3.second - pose.y)
                    org.opencv.imgproc.Imgproc.circle(img, org.opencv.core.Point(px[0], px[1]), r.toInt(), colors[s3.third], -1)
                }
                val blobs = detector.detect(img).filter { !it.stacked }
                val dets = blobs.map { PixelDetection(it.u, it.v, it.color, it.radius) }
                val frame = FrameBalls(++seq, t, true, 0.012, 4.0, dets, blobs)
                val tick = tracker.tick(t, dets, pose)
                val balls = ballMap.update(
                    t, tracker.confirmedTracks().map { TrackState(it.id, it.x[0], it.x[1], it.x[2], it.x[3], tracker.colorOf(it.id)) },
                    { _, _ -> true }, { _, _ -> false })
                val aim = selector.select(balls, pose.x, pose.y)
                val bgr = org.opencv.core.Mat()
                org.opencv.imgproc.Imgproc.cvtColor(img, bgr, org.opencv.imgproc.Imgproc.COLOR_RGBA2BGR)
                val buf = org.opencv.core.MatOfByte()
                org.opencv.imgcodecs.Imgcodecs.imencode(".jpg", bgr, buf)
                board.frame = WebFrame(seq, buf.toArray())
                board.frameDets = WebJson.dets(frame)
                board.state = WebJson.state(
                    StreamJson.meta(intr, mount, false, AutoDogVision, AutoDogTuning),
                    StreamJson.tick(frame, pose, tick, tracker, balls, aim, selector.mode, "diagnostics", DrivePower.STOP, 10.0),
                    seq, board.frameDets, cfg.fieldWidth, targeting.keepOut, "STREAMING 10 fps (made up)", "init")
                img.release(); bgr.release(); buf.release()
                Thread.sleep(100)
            }
        }
    }
}
