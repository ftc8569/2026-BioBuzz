package org.firstinspires.ftc.teamcode.sim

import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.BallDetector
import org.firstinspires.ftc.teamcode.autodog.BallVisionProcessor
import org.firstinspires.ftc.teamcode.autodog.FrameBalls
import org.firstinspires.ftc.teamcode.autodog.PixelDetection
import org.firstinspires.ftc.teamcode.autodog.Projector
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapScriptPacket
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import org.firstinspires.ftc.teamcode.vision.SnapVisionFrame
import org.firstinspires.ftc.teamcode.vision.Vec3
import org.mockito.Mockito.mock
import org.mockito.Mockito.`when`
import org.mockito.Mockito.withSettings
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.core.Point
import org.opencv.core.Scalar
import org.opencv.imgproc.Imgproc
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot

private const val INCH = 0.0254

/**
 * The globalShutter webcam: draws the balls through the tracker's camera model and runs the real
 * detector on the picture. The floor is plain grey, so this says nothing about color thresholds
 * under real light.
 */
class SimBallCamera(private val world: SimWorld, private val pitchErrorDeg: Double = 0.0) {
    companion object {
        const val PERIOD = 0.05
        /** The default [SimParams.cameraLatencySeconds]. */
        const val LATENCY = 0.06
        private val GREY = Scalar(110.0, 110.0, 110.0, 255.0)
        private val PAINT = mapOf('Y' to Scalar(240.0, 210.0, 30.0, 255.0),
            'R' to Scalar(210.0, 40.0, 40.0, 255.0), 'B' to Scalar(30.0, 70.0, 200.0, 255.0))
    }

    private val tune = AutoDogTuning
    private val mount = tune.mount().let { it.copy(pitchRad = it.pitchRad + Math.toRadians(pitchErrorDeg)) }
    private val projector = Projector(tune.intrinsics(), mount, 0.0, 10.0)
    private val detector = BallDetector()
    private val image = Mat(720, 1280, CvType.CV_8UC4, GREY)
    private val waiting = ArrayDeque<Pair<Double, FrameBalls>>()
    private var nextAt = 0.0
    private var seq = 0L
    private var latest: FrameBalls? = null
    /** Set to stop the frames, as an unplugged camera does. */
    var unplugged = false

    val processor: BallVisionProcessor = mock(BallVisionProcessor::class.java, withSettings().stubOnly())
        .also { `when`(it.latest).thenAnswer { latest } }

    fun update() {
        if (!unplugged && world.t >= nextAt) {
            nextAt = world.t + PERIOD
            draw()
            val blobs = detector.detect(image).filter { !it.stacked }
            val latency = world.params.cameraLatencySeconds
            waiting.addLast(world.t + latency to FrameBalls(++seq, world.nanos / 1e9, true, latency, 0.0,
                blobs.map { PixelDetection(it.u, it.v, it.color, it.radius) }, blobs))
        }
        while (waiting.isNotEmpty() && waiting.first().first <= world.t) latest = waiting.removeFirst().second
    }

    private fun draw() {
        image.setTo(GREY)
        val robot = world.pose
        projector.setPose(robot.x * INCH, robot.y * INCH, robot.h)
        val lens = robot * SimPose(mount.x / INCH, mount.y / INCH, mount.yawRad)
        val seen = world.balls.map { it to lens.inverse() * SimPose(it.x, it.y, 0.0) }
            // Past 65 degrees to the side the lens model folds back into the picture.
            .filter { (_, b) -> b.x > 2 && abs(atan2(b.y, b.x)) < 65 * PI / 180 && hypot(b.x, b.y) < 160 }
            .sortedByDescending { (_, b) -> hypot(b.x, b.y) }
        for ((ball, _) in seen) {
            val r = ball.radius * INCH
            val center = projector.fieldToPixel(ball.x * INCH, ball.y * INCH, r) ?: continue
            val top = projector.fieldToPixel(ball.x * INCH, ball.y * INCH, 2 * r) ?: continue
            val px = hypot(center[0] - top[0], center[1] - top[1])
            Imgproc.circle(image, Point(center[0], center[1]), Math.round(px).toInt(), PAINT.getValue(ball.color), -1)
        }
    }
}

/** The Limelight's HIVE fit, exact but late. It sees the HIVE when the robot roughly faces the field's center. */
class SimHiveCamera(private val world: SimWorld, private val millis: () -> Double) {
    companion object {
        const val PERIOD = 0.05
        const val LATENCY = 0.05
        const val HALF_VIEW = 40 * PI / 180
    }

    private val waiting = ArrayDeque<Pair<Double, SnapVisionFrame>>()
    private var nextAt = 0.0
    private var latest = SnapVisionFrame()
    /** Tips of the red and blue HIVE, as the vision reports them (rad). */
    var redAngle = 0.0
    var blueAngle = 0.0

    val camera: SnapScriptVision = mock(SnapScriptVision::class.java, withSettings().stubOnly())
        .also { `when`(it.read()).thenAnswer { latest } }

    fun update() {
        if (world.t >= nextAt) {
            nextAt = world.t + PERIOD
            val p = world.pose
            val half = SimWorld.FIELD / 2
            val sees = abs(wrapRadians(atan2(half - p.y, half - p.x) - p.h)) < HALF_VIEW
            val now = millis()
            waiting.addLast(world.t + LATENCY to if (!sees) SnapVisionFrame(status = "No valid HIVE fit") else {
                val robot = RobotPose((p.x - half) * INCH, (p.y - half) * INCH, wrapRadians(p.h))
                SnapVisionFrame(SnapScriptPacket(Vec3(robot.xMeters, robot.yMeters, 0.3), robot, redAngle, blueAngle, now, false),
                    now, 3.0, now + LATENCY * 1000, "Tracking")
            })
        }
        while (waiting.isNotEmpty() && waiting.first().first <= world.t) latest = waiting.removeFirst().second
    }
}
