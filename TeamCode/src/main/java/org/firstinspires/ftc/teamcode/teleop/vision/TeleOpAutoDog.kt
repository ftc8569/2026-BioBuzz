package org.firstinspires.ftc.teamcode.teleop.vision

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.autodog.ballCamera
import org.firstinspires.ftc.teamcode.autodog.Aim
import org.firstinspires.ftc.teamcode.autodog.AutoDogCamera
import org.firstinspires.ftc.teamcode.autodog.AutoDogChaseTeleOp
import org.firstinspires.ftc.teamcode.autodog.AutoDogPipeline
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.BallVisionProcessor
import org.firstinspires.ftc.teamcode.autodog.ChaseController
import org.firstinspires.ftc.teamcode.autodog.ChaseMode
import org.firstinspires.ftc.teamcode.autodog.DrivePower
import org.firstinspires.ftc.teamcode.autodog.FieldFrame
import org.firstinspires.ftc.teamcode.autodog.PushWatch
import kotlin.math.cos
import kotlin.math.sin

/**
 * Auto Dog ball chasing inside the main TeleOp. It runs the same [AutoDogPipeline] and chase law
 * as AutoDogChaseTeleOp (see docs/autodog.md), fed with the TeleOp's own Pinpoint pose instead
 * of a second localizer.
 *
 * The TeleOp resets its pose to zero at START, so that pose is placed on the field at
 * AutoDogTuning.startXInches / startYInches / startHeadingDeg, like the standalone chase.
 *
 * Camera frames are processed on the VisionPortal thread; [update] only reads the newest result,
 * so it does no hardware I/O in the TeleOp loop.
 */
internal class TeleOpAutoDog(
    private val processor: BallVisionProcessor,
    private val camera: AutoDogCamera?,
    private val clock: () -> Double = { System.nanoTime() / 1e9 },
) {
    private val chase = ChaseController()
    /** Made by [reset]; until then there is nothing to update. */
    private var pipeline: AutoDogPipeline? = null
    private var waitingForPose = false
    private var push = PushWatch(AutoDogTuning.autoPickupDistanceM, AutoDogTuning.pushStopS)
    /** True once a camera frame could be placed on the field. */
    private var sawFrame = false
    private var robotX = 0.0
    private var robotY = 0.0
    private var robotTheta = 0.0

    /** The ball or group to chase, or null when there is nothing fresh to chase. */
    val aim: Aim? get() = pipeline?.aim

    val cameraStatus: String
        get() = camera?.status ?: "not opened"

    val chaseModeLabel: String get() = pipeline?.selector?.mode?.label ?: ChaseMode.of(AutoDogTuning.chaseMode).label

    /** Call during init so the exposure, gain and white balance lock before START. */
    fun updateCameraLock() { camera?.lock?.update(clock()) }

    /** Build the pipeline with the tuning as it is at START (Panels edits during init apply). */
    fun reset() {
        startTracking()
        push = PushWatch(AutoDogTuning.autoPickupDistanceM, AutoDogTuning.pushStopS)
    }

    private fun startTracking() {
        pipeline = AutoDogPipeline.fromTuning({ processor.latest }, startAfterSeq = processor.latest?.seq ?: 0L)
        waitingForPose = false
        sawFrame = false
    }

    /** True after the chase gave up on a ball that it pushed and did not collect, until [released]. */
    val gaveUp: Boolean get() = push.pushing

    /** The driver or a shot has the robot: the next chase starts afresh. */
    fun released() = push.reset()

    /** Feed this loop's pose (TeleOp inches/radians) and any new camera frame; then pick a target. */
    fun update(pose: Pose?) {
        if (pose == null) {
            // Never interpolate a capture across lost odometry. Discard the map and every
            // frame up to recovery, without clearing a latched push timeout.
            pipeline = null
            waitingForPose = true
            sawFrame = false
            return
        }
        if (waitingForPose) startTracking()
        val pipeline = pipeline ?: return
        val now = clock()
        camera?.lock?.update(now)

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
        pipeline.update(now, rx, ry, robotTheta)
        if (pipeline.lastTick?.pose != null) sawFrame = true
    }

    /**
     * Robot-relative chase powers toward [aim], or null when there is no target or the chase [gaveUp].
     * Call it once per loop while the chase has the robot, and [released] when it has not.
     */
    fun chasePower(): DrivePower? {
        val target = aim ?: return null
        if (push.update(clock(), target.ballId, target.distance)) return null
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
        if (gaveUp) return "stopped, the ball does not go in (full?). Let go of A"
        val target = aim ?: return if (sawFrame) "nothing to chase" else "no camera frame yet"
        return if (target.kind == "group") {
            "group of %d, %.2f m away".format(target.count, target.distance)
        } else {
            "ball #%d %s, %.2f m away".format(target.ballId, target.color ?: '?', target.distance)
        }
    }

    fun close() {
        camera?.close()
    }

    companion object {
        /** Open the ball camera if it is in the robot configuration; null leaves TeleOp unchanged. */
        fun open(hardwareMap: HardwareMap, clock: () -> Double = { System.nanoTime() / 1e9 }): TeleOpAutoDog? {
            hardwareMap.ballCamera() ?: return null
            // AutoDogCamera logs why a camera did not open; the TeleOp then runs without it.
            val camera = AutoDogCamera(hardwareMap)
            return if (camera.isOpen) TeleOpAutoDog(camera.processor, camera, clock) else null
        }
    }
}
