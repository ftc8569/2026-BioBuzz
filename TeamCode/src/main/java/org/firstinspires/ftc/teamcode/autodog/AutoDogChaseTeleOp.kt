package org.firstinspires.ftc.teamcode.autodog

import android.util.Log
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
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

        val camera = AutoDogCamera(hardwareMap)
        val processor = camera.processor
        val portal = camera.portal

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
        val cameraLock = camera.lock
        while (opModeInInit()) {
            cameraLock.update(System.nanoTime() / 1e9)
            out.addLine("Auto Dog (on-robot tracker)")
            out.addData("Camera lock", cameraLock.status)
            out.addData("Camera", camera.status)
            if (portal != null) processor.latest?.let { out.addData("Sees", describe(it)) }
            out.addData("Test stream", streamState())
            out.update()
            streamFrame()
            sleep(50)
        }
        if (isStopRequested) {
            camera.close()
            stream?.close()
            return
        }

        // The mount, the field gate and the chase mode are read here, when START is pressed.
        var dog = AutoDogPipeline.fromTuning({ processor.latest }, startAfterSeq = processor.latest?.seq ?: 0L)
        var recovering = false
        var lastLog = 0.0
        try {
            while (opModeIsActive()) {
                val pose = odometry.readTracker()
                val now = System.nanoTime() / 1e9
                cameraLock.update(now) // in case START came before the camera had settled
                if (pose == null) {
                    if (!recovering) driver.stop()
                    recovering = true
                    out.addLine("Pinpoint unavailable, chase stopped")
                    out.update()
                    continue
                }
                if (recovering) dog = dog.restartTracking()
                val tracker = dog.tracker
                val selector = dog.selector
                recovering = false
                val (rx, ry, theta) = pose

                dog.stepMode(gamepad1.dpad_left || gamepad1.dpad_right, gamepad1.dpad_right)
                val aim = dog.update(now, rx, ry, theta)
                val balls = dog.balls
                val lastTick = dog.lastTick
                val lastFrame = dog.lastFrame
                val fps = dog.fps
                val visionFresh = dog.visionFresh

                driver.step(gamepad1, rx, ry, theta, aim?.let { it.x to it.y })

                // Use the exact frame processed by the tracker, even if the camera has advanced.
                if (dog.tookFrame && lastFrame != null && stream?.connected == true) {
                    stream.sendTick(StreamJson.tick(
                        lastFrame, pose, lastTick, tracker, balls, aim, selector.mode,
                        driver.mode, driver.power, fps))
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
                out.addData("Camera", camera.status)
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
                    camera.close()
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
        const val CAMERA_NAME = "cam"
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
