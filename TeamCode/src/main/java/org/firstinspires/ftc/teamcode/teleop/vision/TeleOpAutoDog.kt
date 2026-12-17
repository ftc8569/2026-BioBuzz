package org.firstinspires.ftc.teamcode.teleop.vision

import android.util.Log
import android.util.Size
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName
import org.firstinspires.ftc.teamcode.autodog.Aim
import org.firstinspires.ftc.teamcode.autodog.AutoDogChaseTeleOp
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.BallMap
import org.firstinspires.ftc.teamcode.autodog.BallTracker
import org.firstinspires.ftc.teamcode.autodog.BallVisionProcessor
import org.firstinspires.ftc.teamcode.autodog.CameraView
import org.firstinspires.ftc.teamcode.autodog.ChaseController
import org.firstinspires.ftc.teamcode.autodog.ChaseMode
import org.firstinspires.ftc.teamcode.autodog.DrivePower
import org.firstinspires.ftc.teamcode.autodog.FieldFrame
import org.firstinspires.ftc.teamcode.autodog.Gating
import org.firstinspires.ftc.teamcode.autodog.MapBall
import org.firstinspires.ftc.teamcode.autodog.Selector
import org.firstinspires.ftc.teamcode.autodog.TrackState
import org.firstinspires.ftc.teamcode.autodog.TrackerConfig
import org.firstinspires.ftc.teamcode.autodog.cameraLockFor
import org.firstinspires.ftc.vision.VisionPortal
import kotlin.math.cos
import kotlin.math.sin

/**
 * Auto Dog ball chasing inside the main TeleOp. It uses the same detector, tracker, ball map,
 * selector and chase law as AutoDogChaseTeleOp (see docs/autodog.md), fed with the TeleOp's
 * own Pinpoint pose instead of a second localizer.
 *
 * The TeleOp resets its pose to zero at START, so that pose is placed on the field at
 * AutoDogTuning.startXInches / startYInches / startHeadingDeg, like the standalone chase.
 *
 * Camera frames are processed on the VisionPortal thread; [update] only reads the newest result,
 * so it does no hardware I/O in the TeleOp loop.
 */
internal class TeleOpAutoDog(
    private val processor: BallVisionProcessor,
    private val portal: VisionPortal?,
    private val clock: () -> Double = { System.nanoTime() / 1e9 },
) {
    private val cameraLock = cameraLockFor(portal)
    private val chase = ChaseController()
    private var tracker: BallTracker? = null
    private var ballMap: BallMap? = null
    private var selector: Selector? = null
    private var view: CameraView? = null
    private var balls: List<MapBall> = emptyList()
    private var lastSeq = 0L
    private var lastTickAt = Double.NEGATIVE_INFINITY
    private var robotX = 0.0
    private var robotY = 0.0
    private var robotTheta = 0.0

    /** The ball or group to chase, or null when there is nothing fresh to chase. */
    var aim: Aim? = null
        private set

    val cameraStatus: String
        get() = portal?.let { "%s %.0f fps".format(it.cameraState, it.fps) } ?: "not opened"

    val chaseModeLabel: String get() = selector?.mode?.label ?: ChaseMode.of(AutoDogTuning.chaseMode).label

    /** Call during init so the exposure, gain and white balance lock before START. */
    fun updateCameraLock() = cameraLock.update(clock())

    /** Build the tracker with the tuning as it is at START (Panels edits during init apply). */
    fun reset() {
        val tune = AutoDogTuning
        val intrinsics = tune.intrinsics()
        val mount = tune.mount()
        val cfg = TrackerConfig.biobuzz().apply { gateField = tune.gateField }
        tracker = BallTracker(intrinsics, mount, cfg)
        val map = BallMap(tune.targeting(cfg.fieldWidth))
        ballMap = map
        selector = Selector(map.cfg, ChaseMode.of(tune.chaseMode))
        view = CameraView(intrinsics, mount, cfg.ballRadius, cfg.maxRange)
        balls = emptyList()
        lastSeq = processor.latest?.seq ?: 0L
        lastTickAt = Double.NEGATIVE_INFINITY
        aim = null
    }

    /** Feed this loop's pose (TeleOp inches/radians) and any new camera frame; then pick a target. */
    fun update(pose: Pose) {
        val tracker = tracker ?: return
        val map = checkNotNull(ballMap)
        val now = clock()
        cameraLock.update(now)

        val tune = AutoDogTuning
        val startHeading = Math.toRadians(tune.startHeadingDeg)
        val c = cos(startHeading)
        val s = sin(startHeading)
        val fieldX = tune.startXInches + c * pose.x() - s * pose.y()
        val fieldY = tune.startYInches + s * pose.x() + c * pose.y()
        val (rx, ry) = FieldFrame.inchesToTracker(fieldX, fieldY)
        robotX = rx
        robotY = ry
        robotTheta = startHeading + pose.heading()
        tracker.poses.add(now, rx, ry, robotTheta)

        val frame = processor.latest
        if (frame != null && frame.seq != lastSeq) {
            lastSeq = frame.seq
            val tick = tracker.tick(frame.t, frame.detections)
            // A frame the pose buffer cannot place is not evidence of where balls are.
            val seenFrom = tick.pose
            if (seenFrom != null) {
                lastTickAt = now
                val footprint = Gating.robotFootprint(tracker.cfg, seenFrom)
                val sight = checkNotNull(view)
                balls = map.update(
                    frame.t,
                    tracker.confirmedTracks().map {
                        TrackState(it.id, it.x[0], it.x[1], it.x[2], it.x[3], tracker.colorOf(it.id))
                    },
                    { x, y -> sight.sees(seenFrom, x, y, tune.viewRangeM) },
                    { x, y -> Gating.pointInPolygon(x, y, footprint) },
                )
            }
        }

        // Camera stalled or unplugged: chase nothing rather than a stale map.
        val visionFresh = now - lastTickAt < tune.maxTargetAgeS
        aim = if (visionFresh) checkNotNull(selector).select(balls, rx, ry) else null
    }

    /** Robot-relative chase powers toward [aim], or null when there is no target. */
    fun chasePower(): DrivePower? {
        val target = aim ?: return null
        val tune = AutoDogTuning
        chase.kTurn = tune.kTurn
        chase.kForward = tune.kForward
        chase.kStrafe = tune.kStrafe
        chase.maxForward = tune.maxForward
        chase.maxStrafe = tune.maxStrafe
        chase.maxTurn = tune.maxTurn
        chase.intakeOffset = tune.intakeOffset
        return chase.compute(robotX, robotY, robotTheta, target.x, target.y)
    }

    fun describeTarget(): String {
        val target = aim ?: return if (lastTickAt.isInfinite()) "no camera frame yet" else "nothing to chase"
        return if (target.kind == "group") {
            "group of %d, %.2f m away".format(target.count, target.distance)
        } else {
            "ball #%d %s, %.2f m away".format(target.ballId, target.color ?: '?', target.distance)
        }
    }

    fun close() {
        portal?.close()
    }

    companion object {
        private const val TAG = "AutoDog"

        /** Open the ball camera if it is in the robot configuration; null leaves TeleOp unchanged. */
        fun open(hardwareMap: HardwareMap): TeleOpAutoDog? {
            val webcam = hardwareMap.tryGet(WebcamName::class.java, AutoDogChaseTeleOp.CAMERA_NAME) ?: return null
            val tune = AutoDogTuning
            val processor = BallVisionProcessor()
            return try {
                val portal = VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(Size(tune.camWidthPx, tune.camHeightPx))
                    // MJPEG: uncompressed YUY2 cannot carry 1280x720 at a useful frame rate over USB 2.
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(false)
                    .addProcessor(processor)
                    .build()
                TeleOpAutoDog(processor, portal)
            } catch (e: Exception) {
                Log.e(TAG, "ball camera '${AutoDogChaseTeleOp.CAMERA_NAME}' failed to open", e)
                null
            }
        }
    }
}
