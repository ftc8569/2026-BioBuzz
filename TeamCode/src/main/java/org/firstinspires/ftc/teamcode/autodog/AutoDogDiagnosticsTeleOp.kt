package org.firstinspires.ftc.teamcode.autodog

import android.util.Log
import android.util.Size
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName
import org.firstinspires.ftc.vision.VisionPortal

/**
 * The auto dog without the driving, for tuning. It runs the camera, the detector, the
 * tracker and the choice of what to chase exactly as "Auto Dog Chase" does, and serves
 * them as a web page (AutoDogWeb): open http://192.168.43.1:8570 in a browser on the
 * robot's Wi-Fi. The page shows the camera with every detected ball circled, the field map
 * with the tracks, the aim and the FLOWER zones, why detections were rejected, and an
 * input for every detector threshold. A laptop can pull frames and push thresholds:
 * BioBuzzAutoDog, `python -m autodog.robotweb`. See docs/autodog.md.
 *
 * This OpMode never commands a motor. It does not open the drive or the intake at all, so
 * the robot can be pushed around the FIELD by hand while it runs. The pose is read from the
 * Pinpoint. Everything runs from INIT on; START changes nothing but the label on the page.
 *
 * The robot must be still when INIT is pressed: the Pinpoint localizer is set up then.
 */
@TeleOp(name = "Auto Dog Diagnostics", group = "AutoDog")
class AutoDogDiagnosticsTeleOp : LinearOpMode() {

    override fun runOpMode() {
        val out = JoinedTelemetry(telemetry, PanelsTelemetry.ftcTelemetry)
        val odometry = ChaseOdometry(hardwareMap)
        val tune = AutoDogTuning
        odometry.setStart(tune.startXInches, tune.startYInches, Math.toRadians(tune.startHeadingDeg))

        val processor = BallVisionProcessor()
        processor.jpegQuality = tune.webJpegQuality
        processor.jpegEveryS = if (tune.webFps > 0) 1.0 / tune.webFps else 0.0
        var cameraError: String? = null
        val portal: VisionPortal? = try {
            VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName::class.java, AutoDogChaseTeleOp.CAMERA_NAME))
                .setCameraResolution(Size(tune.camWidthPx, tune.camHeightPx))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(processor)
                .build()
        } catch (e: Exception) {
            cameraError = e.message ?: e.javaClass.simpleName
            Log.e(TAG, "camera '${AutoDogChaseTeleOp.CAMERA_NAME}' failed to open", e)
            null
        }

        val intrinsics = tune.intrinsics()
        val mount = tune.mount()
        val cfg = TrackerConfig.biobuzz().apply { gateField = tune.gateField }
        val tracker = BallTracker(intrinsics, mount, cfg)
        val targeting = tune.targeting(cfg.fieldWidth)
        val ballMap = BallMap(targeting)
        val selector = Selector(ballMap.cfg, ChaseMode.of(tune.chaseMode))
        val view = CameraView(intrinsics, mount, cfg.ballRadius, cfg.maxRange)
        val board = DiagnosticsBoard()

        var webError: String? = null
        val web: AutoDogWeb? = try {
            AutoDogWeb(tune.webPort, { board.frame }, { board.state })
        } catch (e: Exception) {
            webError = e.message ?: e.javaClass.simpleName
            Log.e(TAG, "web page could not listen on port ${tune.webPort}", e)
            null
        }

        var balls: List<MapBall> = emptyList()
        var dpadWasDown = false
        var fps = 0.0
        var lastSeq = 0L
        var lastTickAt = Double.NEGATIVE_INFINITY
        var lastTick: TickResult? = null
        var lastFrame: FrameBalls? = null
        var tickJson: String? = null
        val cameraLock = cameraLockFor(portal)
        try {
            while (!isStopRequested && (opModeInInit() || opModeIsActive())) {
                val loc = odometry.read()
                val now = System.nanoTime() / 1e9
                cameraLock.update(now)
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
                    frame.jpeg?.let { board.frame = WebFrame(frame.seq, it); board.frameDets = WebJson.dets(frame) }
                }

                // Dpad left and right step through the chase modes, as in "Auto Dog Chase".
                val dpad = gamepad1.dpad_left || gamepad1.dpad_right
                if (dpad && !dpadWasDown) {
                    val modes = ChaseMode.values()
                    val step = if (gamepad1.dpad_right) 1 else modes.size - 1
                    selector.mode = modes[(selector.mode.ordinal + step) % modes.size]
                }
                dpadWasDown = dpad

                val visionFresh = now - lastTickAt < tune.maxTargetAgeS
                val aim = if (visionFresh) selector.select(balls, rx, ry) else null

                val camera = if (portal == null) {
                    "'${AutoDogChaseTeleOp.CAMERA_NAME}' NOT OPENED: $cameraError"
                } else {
                    "%s %.0f fps; %s".format(portal.cameraState, portal.fps, cameraLock.status)
                }
                lastFrame?.let {
                    tickJson = StreamJson.tick(
                        it, TrackerPose(rx, ry, theta), lastTick, tracker, balls, aim, selector.mode,
                        "diagnostics", DrivePower.STOP, fps)
                }
                board.state = WebJson.state(
                    StreamJson.meta(intrinsics, mount, tune.camUpsideDown, AutoDogVision, tune), tickJson,
                    board.frame?.seq ?: 0L, board.frameDets, cfg.fieldWidth, targeting.keepOut, camera,
                    if (opModeIsActive()) "running" else "init")

                out.addLine("Auto Dog Diagnostics: the motors are never driven")
                out.addData("Web page", when {
                    web == null -> "NOT SERVED: $webError"
                    else -> "http://192.168.43.1:${web.port} (%d requests)".format(web.requests)
                })
                out.addData("Camera", camera)
                out.addData("Chasing (dpad left/right)", selector.mode.label)
                out.addData("Would aim at", when {
                    portal == null -> "no camera"
                    !visionFresh -> "no fresh camera frame"
                    aim == null -> "nothing to chase"
                    else -> "%s %s at %.2f, %.2f (%.2f m away)".format(aim.kind, aim.color ?: '?', aim.x, aim.y, aim.distance)
                })
                out.addData("Tracks", "%d confirmed of %d".format(tracker.confirmedTracks().size, tracker.tracks.size))
                out.addData("Pose (tracker m)", "%.2f, %.2f, %.0f deg".format(rx, ry, Math.toDegrees(theta)))
                out.update()
            }
        } finally {
            // No motors to stop: this OpMode never opened them. A camera that fails to close cannot keep the port.
            try {
                portal?.close()
            } finally {
                web?.close()
            }
        }
    }

    companion object {
        private const val TAG = "AutoDogDiag"
    }
}

/** What the OpMode loop publishes for the web threads to read. */
class DiagnosticsBoard {
    @Volatile var frame: WebFrame? = null
    @Volatile var frameDets = "[]"
    @Volatile var state = "{\"meta\":null,\"tick\":null,\"frame\":{\"n\":0,\"dets\":[]},\"field\":0,\"flowers\":[]," +
        "\"camera\":\"starting\",\"phase\":\"init\",\"params\":{}}"
}
