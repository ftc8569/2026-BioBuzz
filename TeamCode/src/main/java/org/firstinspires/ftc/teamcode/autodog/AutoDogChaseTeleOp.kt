package org.firstinspires.ftc.teamcode.autodog

import android.util.Log
import android.util.Size
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl
import org.firstinspires.ftc.vision.VisionPortal

/**
 * Auto dog chase, running entirely on the robot. The global shutter webcam on the
 * Control Hub finds POLLEN and NECTAR (BallVisionProcessor), BallTracker follows each
 * ball in field coordinates using Pinpoint odometry, BallMap remembers the balls, Selector
 * picks one ball or one group of them for the chase mode, and ChaseDriver drives onto it
 * while a driver holds A. Dpad left and right change the chase mode. See docs/autodog.md.
 *
 * Test stream: while a laptop is connected (python autodog_run.py watch), every tick and a
 * few camera frames per second go to it, so a run can be reviewed and tuned from there.
 *
 * The robot must be still during init: the Pinpoint localizer is set up then.
 */
@TeleOp(name = "Auto Dog Chase", group = "Test")
class AutoDogChaseTeleOp : LinearOpMode() {

    override fun runOpMode() {
        val out = JoinedTelemetry(telemetry, PanelsTelemetry.ftcTelemetry)
        val drive = DriveSubsystem(hardwareMap)
        val intake = IntakeSubsystem(hardwareMap)
        val odometry = ChaseOdometry(hardwareMap)
        val driver = ChaseDriver(drive, intake)
        val tune = AutoDogTuning
        odometry.setStart(tune.startXInches, tune.startYInches, Math.toRadians(tune.startHeadingDeg))

        val processor = BallVisionProcessor()
        var cameraError: String? = null
        val portal: VisionPortal? = try {
            VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName::class.java, CAMERA_NAME))
                .setCameraResolution(Size(tune.camWidthPx, tune.camHeightPx))
                // MJPEG: uncompressed YUY2 cannot carry 1280x720 at a useful frame rate over USB 2.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(processor)
                .build()
        } catch (e: Exception) {
            cameraError = e.message ?: e.javaClass.simpleName
            Log.e(TAG, "camera '$CAMERA_NAME' failed to open", e)
            null
        }

        val intrinsics = tune.intrinsics()
        val mount = tune.mount()
        val stream: AutoDogStream? = if (!tune.streamEnabled) null else try {
            AutoDogStream(tune.streamPort) { StreamJson.meta(intrinsics, mount, tune.camUpsideDown, AutoDogVision, tune) }
        } catch (e: Exception) {
            Log.e(TAG, "test stream could not listen on port ${tune.streamPort}", e)
            null
        }
        var lastStreamedFrame = 0L
        // Camera frames go out during init too, so the mount and the colors can be checked before START.
        fun streamFrame() {
            if (stream == null) return
            processor.jpegQuality = tune.streamJpegQuality
            processor.jpegEveryS = if (stream.connected && tune.streamFps > 0) 1.0 / tune.streamFps else 0.0
            val frame = processor.latest ?: return
            val jpeg = frame.jpeg ?: return
            if (frame.seq != lastStreamedFrame) {
                lastStreamedFrame = frame.seq
                stream.sendFrame(frame.seq, jpeg)
            }
        }
        fun streamState() = when {
            stream == null -> "off"
            stream.connected -> "laptop connected, port ${stream.port}, dropped ${stream.dropped}"
            else -> "waiting for a laptop on port ${stream.port}"
        }

        // Show the camera and what it detects during init, so the mount and the color
        // thresholds can be checked on the Driver Station camera stream before driving.
        val cameraLock = cameraLockFor(portal)
        while (opModeInInit()) {
            cameraLock.update(System.nanoTime() / 1e9)
            out.addLine("Auto Dog (on-robot tracker)")
            out.addData("Camera lock", cameraLock.status)
            if (portal == null) {
                out.addData("Camera", "'$CAMERA_NAME' NOT OPENED: $cameraError")
            } else {
                out.addData("Camera", "%s %.0f fps".format(portal.cameraState, portal.fps))
                processor.latest?.let { out.addData("Sees", describe(it)) }
            }
            out.addData("Test stream", streamState())
            out.update()
            streamFrame()
            sleep(50)
        }
        if (isStopRequested) {
            portal?.close()
            stream?.close()
            return
        }

        val cfg = TrackerConfig.biobuzz().apply { gateField = tune.gateField }
        val tracker = BallTracker(intrinsics, mount, cfg)
        val ballMap = BallMap(tune.targeting(cfg.fieldWidth))
        val selector = Selector(ballMap.cfg, ChaseMode.of(tune.chaseMode))
        val view = CameraView(intrinsics, mount, cfg.ballRadius, cfg.maxRange)
        var balls: List<MapBall> = emptyList()
        var dpadWasDown = false
        var fps = 0.0
        var lastSeq = processor.latest?.seq ?: 0L
        var lastTickAt = Double.NEGATIVE_INFINITY
        var lastTick: TickResult? = null
        var lastFrame: FrameBalls? = null
        var lastLog = 0.0
        var lastSent = 0L
        try {
            while (opModeIsActive()) {
                val loc = odometry.read()
                val now = System.nanoTime() / 1e9
                cameraLock.update(now) // in case START came before the camera had settled
                val (rx, ry) = FieldFrame.inchesToTracker(loc.x(), loc.y())
                val theta = loc.heading()
                tracker.poses.add(now, rx, ry, theta)

                val frame = processor.latest
                if (frame != null && frame.seq != lastSeq) {
                    lastSeq = frame.seq
                    val before = lastFrame
                    if (before != null && frame.t > before.t) fps = 0.9 * fps + 0.1 / (frame.t - before.t)
                    lastFrame = frame
                    val tick = tracker.tick(frame.t, frame.detections)
                    lastTick = tick
                    // A frame the pose buffer cannot place is not evidence of where balls are.
                    val seenFrom = tick.pose
                    if (seenFrom != null) {
                        lastTickAt = now
                        val footprint = Gating.robotFootprint(cfg, seenFrom)
                        balls = ballMap.update(
                            frame.t,
                            tracker.confirmedTracks().map {
                                TrackState(it.id, it.x[0], it.x[1], it.x[2], it.x[3], tracker.colorOf(it.id))
                            },
                            { x, y -> view.sees(seenFrom, x, y, tune.viewRangeM) },
                            { x, y -> Gating.pointInPolygon(x, y, footprint) },
                        )
                    }
                }

                // Dpad left and right step through the chase modes.
                val dpad = gamepad1.dpad_left || gamepad1.dpad_right
                if (dpad && !dpadWasDown) {
                    val modes = ChaseMode.values()
                    val step = if (gamepad1.dpad_right) 1 else modes.size - 1
                    selector.mode = modes[(selector.mode.ordinal + step) % modes.size]
                }
                dpadWasDown = dpad

                // Camera stalled or unplugged: stop rather than chase a stale map.
                val visionFresh = now - lastTickAt < tune.maxTargetAgeS
                val aim = if (visionFresh) selector.select(balls, rx, ry) else null

                driver.step(gamepad1, rx, ry, theta, aim?.let { it.x to it.y })

                val newFrame = frame != null && frame.seq != lastSent
                if (stream != null && newFrame) {
                    lastSent = frame!!.seq
                    if (stream.connected) {
                        stream.sendTick(StreamJson.tick(
                            frame, TrackerPose(rx, ry, theta), lastTick, tracker, balls, aim, selector.mode,
                            driver.mode, driver.power, fps))
                    }
                }
                streamFrame()

                val targetText = when {
                    portal == null -> "no camera"
                    !visionFresh -> "no fresh camera frame"
                    aim == null -> "nothing to chase"
                    aim.kind == "group" -> "group of %d at %.2f, %.2f (%.2f m away)".format(
                        aim.count, aim.x, aim.y, aim.distance)
                    else -> "ball #%d %s at %.2f, %.2f (%.2f m away)".format(
                        aim.ballId, aim.color ?: '?', aim.x, aim.y, aim.distance)
                }
                out.addData("Mode", driver.mode)
                out.addData("Chasing (dpad left/right)", selector.mode.label)
                out.addData("Balls on the map", "%d (%d seen now)".format(balls.size, balls.count { it.live }))
                out.addData("Test stream", streamState())
                out.addData("Target", targetText)
                out.addData("Tracks", "%d confirmed of %d".format(tracker.confirmedTracks().size, tracker.tracks.size))
                if (portal == null) {
                    out.addData("Camera", "'$CAMERA_NAME' NOT OPENED: $cameraError")
                } else {
                    out.addData("Camera", "%s %.0f fps".format(portal.cameraState, portal.fps))
                }
                lastFrame?.let { out.addData("Frame", describe(it)) }
                out.addData("Pose (tracker m)", "%.2f, %.2f, %.0f deg".format(rx, ry, Math.toDegrees(theta)))
                val p = driver.power
                out.addData("Cmd fwd/left/turn", "%.2f %.2f %.2f".format(p.forward, p.left, p.turn))
                out.update()

                // Readable over Wi-Fi with: adb logcat -s AutoDog
                if (now - lastLog > 0.2) {
                    lastLog = now
                    Log.i(TAG, "mode=%s pose=%.3f,%.3f,%.3f fwd=%.2f left=%.2f turn=%.2f tracks=%d target=%s frame=%s".format(
                        driver.mode, rx, ry, theta, p.forward, p.left, p.turn, tracker.tracks.size,
                        targetText, lastFrame?.let { describe(it) } ?: "none"))
                }
            }
        } finally {
            // The motors stop first, and a camera or socket that fails to close cannot skip that.
            try {
                driver.stop()
            } finally {
                try {
                    portal?.close()
                } finally {
                    stream?.close()
                }
            }
        }
    }

    private fun describe(f: FrameBalls): String {
        val counts = f.blobs.groupingBy { it.color }.eachCount()
        return "Y%d R%d B%d, detect %.0f ms, latency %.0f ms%s".format(
            counts[TrackerConfig.POLLEN] ?: 0, counts[TrackerConfig.RED_NECTAR] ?: 0,
            counts[TrackerConfig.BLUE_NECTAR] ?: 0, f.processMs, 1000 * f.latencyS,
            if (f.stampUsed) "" else " (no camera time stamp)")
    }

    companion object {
        private const val TAG = "AutoDog"
        /** The webcam's name in the Robot Controller hardware configuration. */
        const val CAMERA_NAME = "globalShutter"
    }
}

/** The lock for the camera of [portal]; with no camera it waits forever. */
fun cameraLockFor(portal: VisionPortal?) = CameraLock(
    { AutoDogTuning.cameraLock() },
    { portal?.cameraState == VisionPortal.CameraState.STREAMING },
    { portal?.getCameraControl(ExposureControl::class.java) },
    { portal?.getCameraControl(GainControl::class.java) },
    { portal?.getCameraControl(WhiteBalanceControl::class.java) },
)
