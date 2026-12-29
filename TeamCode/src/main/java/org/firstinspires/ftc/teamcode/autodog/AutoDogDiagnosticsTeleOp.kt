package org.firstinspires.ftc.teamcode.autodog

import android.util.Log
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp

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

        val camera = AutoDogCamera(hardwareMap)
        val processor = camera.processor
        val portal = camera.portal
        processor.jpegQuality = tune.webJpegQuality
        processor.jpegEveryS = if (tune.webFps > 0) 1.0 / tune.webFps else 0.0

        val dog = AutoDogPipeline.fromTuning({ processor.latest })
        val intrinsics = dog.intrinsics
        val mount = dog.mount
        val cfg = dog.cfg
        val tracker = dog.tracker
        val targeting = dog.targeting
        val selector = dog.selector
        val board = DiagnosticsBoard()

        var webError: String? = null
        val web: AutoDogWeb? = try {
            AutoDogWeb(tune.webPort, { board.frame }, { board.state })
        } catch (e: Exception) {
            webError = e.message ?: e.javaClass.simpleName
            Log.e(TAG, "web page could not listen on port ${tune.webPort}", e)
            null
        }

        var lastWebSeq = 0L
        var tickJson: String? = null
        val cameraLock = camera.lock
        try {
            while (!isStopRequested && (opModeInInit() || opModeIsActive())) {
                val loc = odometry.read()
                val now = System.nanoTime() / 1e9
                cameraLock.update(now)
                val (rx, ry) = FieldFrame.inchesToTracker(loc.x(), loc.y())
                val theta = loc.heading()

                // Dpad left and right step through the chase modes, as in "Auto Dog Chase".
                dog.stepMode(gamepad1.dpad_left || gamepad1.dpad_right, gamepad1.dpad_right)
                val aim = dog.update(now, rx, ry, theta)
                val balls = dog.balls
                val lastTick = dog.lastTick
                val lastFrame = dog.lastFrame
                val fps = dog.fps
                val visionFresh = dog.visionFresh
                if (lastFrame != null && lastFrame.seq != lastWebSeq) {
                    lastWebSeq = lastFrame.seq
                    lastFrame.jpeg?.let { board.frame = WebFrame(lastFrame.seq, it); board.frameDets = WebJson.dets(lastFrame) }
                }

                val cameraText = if (portal == null) camera.status else "${camera.status}; ${cameraLock.status}"
                lastFrame?.let {
                    tickJson = StreamJson.tick(
                        it, TrackerPose(rx, ry, theta), lastTick, tracker, balls, aim, selector.mode,
                        "diagnostics", DrivePower.STOP, fps)
                }
                board.state = WebJson.state(
                    StreamJson.meta(intrinsics, mount, tune.camUpsideDown, AutoDogVision, tune), tickJson,
                    board.frame?.seq ?: 0L, board.frameDets, cfg.fieldWidth, targeting.keepOut, cameraText,
                    if (opModeIsActive()) "running" else "init", cameraLock.limits)

                out.addLine("Auto Dog Diagnostics: the motors are never driven")
                out.addData("Web page", when {
                    web == null -> "NOT SERVED: $webError"
                    else -> "http://192.168.43.1:${web.port} (%d requests)".format(web.requests)
                })
                out.addData("Camera", cameraText)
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
                camera.close()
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
