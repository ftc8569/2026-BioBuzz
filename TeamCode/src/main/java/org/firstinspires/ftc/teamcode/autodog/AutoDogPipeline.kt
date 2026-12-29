package org.firstinspires.ftc.teamcode.autodog

import android.util.Log
import android.util.Size
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.vision.VisionPortal

/** Sideswipe uses cam. Older configurations named the same device globalShutter. */
internal fun HardwareMap.ballCamera(): WebcamName? =
    tryGet(WebcamName::class.java, AutoDogChaseTeleOp.CAMERA_NAME)
        ?: tryGet(WebcamName::class.java, "globalShutter")

/**
 * The ball camera of the auto dog: the `cam` webcam, the detector that runs on its
 * frames, and the lock on its exposure and white balance. A camera that fails to open leaves
 * [portal] null and the reason in [error]; nothing else throws for it.
 */
class AutoDogCamera(hardwareMap: HardwareMap) {
    val processor = BallVisionProcessor()
    var error: String? = null
        private set
    val portal: VisionPortal?

    init {
        var built: VisionPortal? = null
        // A camera that is unplugged, misnamed or whose driver fails to load must not stop the OpMode
        // that wanted it: an autonomous still has its paths to drive.
        val failure = attemptCleanup(null) {
            val tune = AutoDogTuning
            built = VisionPortal.Builder()
                .setCamera(checkNotNull(hardwareMap.ballCamera()) { "Configure cam or globalShutter" })
                .setCameraResolution(Size(tune.camWidthPx, tune.camHeightPx))
                // MJPEG: uncompressed YUY2 cannot carry 1280x720 at a useful frame rate over USB 2.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(processor)
                .build()
        }
        if (failure != null) {
            error = failure.message ?: failure.javaClass.simpleName
            // The log must not turn a missing camera into a failed OpMode either.
            attemptCleanup(null) { Log.e("AutoDog", "Ball camera failed to open", failure) }
        }
        portal = built
    }

    val isOpen: Boolean get() = portal != null

    val lock = cameraLockFor(portal)

    /** For telemetry: the camera's state and frame rate, or why it is not there. */
    val status: String
        get() = if (portal == null) {
            "Ball camera NOT OPENED: $error"
        } else {
            "%s %.0f fps".format(portal.cameraState, portal.fps)
        }

    fun close() {
        portal?.close()
    }
}

/**
 * Everything between a camera frame and the point to drive at: the tracker, the ball map and
 * the choice of what to chase. "Auto Dog Chase", "Auto Dog Diagnostics", the main TeleOp and the
 * chase step of an autonomous routine all run this one loop, so they cannot drift apart.
 *
 * It has no FTC classes: [frames] hands it the newest frame of the camera thread. Call
 * [update] once per loop with the robot's pose in the tracker frame.
 */
class AutoDogPipeline(
    val intrinsics: CameraIntrinsics,
    val mount: CameraMount,
    val cfg: TrackerConfig,
    val targeting: TargetingConfig,
    mode: ChaseMode,
    private val frames: () -> FrameBalls?,
    /** A remembered ball counts as in view only within this distance of the robot (m). */
    private val viewRangeM: () -> Double = { AutoDogTuning.viewRangeM },
    /** There is no aim when the newest processed frame is older than this (s). */
    private val maxTargetAgeS: () -> Double = { AutoDogTuning.maxTargetAgeS },
    /** Frames up to this sequence number are not processed (a frame from before the start). */
    startAfterSeq: Long = 0L,
) {
    val tracker = BallTracker(intrinsics, mount, cfg)
    val ballMap = BallMap(targeting)
    val selector = Selector(ballMap.cfg, mode)
    private val view = CameraView(intrinsics, mount, cfg.ballRadius, cfg.maxRange)

    /** Only a ball for which this is true can be the aim. null: every ball. */
    var allowed: ((MapBall) -> Boolean)? = null

    val balls: List<MapBall> get() = ballMap.balls
    var fps = 0.0
        private set
    var lastTick: TickResult? = null
        private set
    var lastFrame: FrameBalls? = null
        private set
    /** True when the last [update] processed a new camera frame. */
    var tookFrame = false
        private set
    /** The newest frame with a known capture pose is still recent enough to act on. */
    var visionFresh = false
        private set
    var aim: Aim? = null
        private set
    private var lastSeq = startAfterSeq
    private var lastCaptureAt = Double.NEGATIVE_INFINITY

    /** Drop the map, pose history and old frames while retaining the configuration selected at START. */
    internal fun restartTracking() = AutoDogPipeline(
        intrinsics, mount, cfg, targeting, selector.mode, frames,
        viewRangeM, maxTargetAgeS, startAfterSeq = frames()?.seq ?: 0L
    ).also { it.allowed = allowed }

    /** [now] is on the System.nanoTime clock in seconds, as the frames' capture times are. */
    fun update(now: Double, rx: Double, ry: Double, theta: Double, poseSeconds: Double = now): Aim? {
        tookFrame = false
        if (now.isFinite()) {
            tracker.poses.add(poseSeconds, rx, ry, theta)
            val frame = frames()
            if (frame != null && frame.seq != lastSeq) {
                // Consume a bad sequence exactly once. Never feed an invalid time to pose lookup or prediction.
                lastSeq = frame.seq
                val age = now - frame.t
                if (age.isFinite() && age >= 0.0) process(frame)
                else lastCaptureAt = Double.NEGATIVE_INFINITY
            }
        }
        visionFresh = freshDogSample(now, lastCaptureAt, maxTargetAgeS())
        val filter = allowed
        aim = if (visionFresh) selector.select(if (filter == null) balls else balls.filter(filter), rx, ry) else null
        return aim
    }

    private fun process(frame: FrameBalls) {
        tookFrame = true
        val before = lastFrame
        if (before != null && frame.t > before.t) fps = 0.9 * fps + 0.1 / (frame.t - before.t)
        lastFrame = frame
        val tick = tracker.tick(frame.t, frame.detections)
        lastTick = tick
        // A frame without a capture pose cannot refresh or clear a remembered ball.
        val seenFrom = tick.pose ?: return
        // Processing and queueing consume part of the allowed target age.
        lastCaptureAt = frame.t
        val confirmed = tracker.tracks.mapNotNull {
            if (it.confirmed(cfg.confirmHits)) TrackState(it.id, it.x[0], it.x[1], it.x[2], it.x[3], it.color)
            else null
        }
        ballMap.update(
            frame.t, confirmed,
            { x, y -> view.sees(seenFrom, x, y, viewRangeM()) },
            { x, y -> Gating.pointInPolygon(x, y, tick.footprint) },
        )
    }

    /** Dpad left and right step through the chase modes; [down] and [right] are the buttons now. */
    fun stepMode(down: Boolean, right: Boolean) {
        if (down && !dpadWasDown) {
            val modes = ChaseMode.entries
            selector.mode = modes[(selector.mode.ordinal + (if (right) 1 else modes.size - 1)) % modes.size]
        }
        dpadWasDown = down
    }
    private var dpadWasDown = false

    companion object {
        /**
         * The pipeline as AutoDogTuning describes it now, on the frames of [frames]. The FLOWERS and the HIVE
         * frame stand where [fieldSize] (m) puts the middle of the FIELD: the tracker's, or an auto's 141.5 in.
         */
        fun fromTuning(frames: () -> FrameBalls?, startAfterSeq: Long = 0L, fieldSize: Double? = null): AutoDogPipeline {
            val tune = AutoDogTuning
            val cfg = TrackerConfig.biobuzz().apply { gateField = tune.gateField }
            return AutoDogPipeline(
                tune.intrinsics(), tune.mount(), cfg, tune.targeting(fieldSize ?: cfg.fieldWidth),
                ChaseMode.of(tune.chaseMode), frames, startAfterSeq = startAfterSeq)
        }
    }
}

internal fun freshDogSample(now: Double, timestamp: Double, maxAgeS: Double): Boolean {
    val age = now - timestamp
    return maxAgeS.isFinite() && age >= 0.0 && age < maxAgeS
}
