package org.firstinspires.ftc.teamcode.teleop.vision

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.vision.HiveVisionTuning
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import org.firstinspires.ftc.teamcode.vision.SnapVisionFrame
import org.firstinspires.ftc.teamcode.vision.TimedVisionPose
import org.firstinspires.ftc.teamcode.vision.VisionOdometryFusion
import org.firstinspires.ftc.teamcode.vision.isFinite
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/** Samples SnapScript once per frame and aligns it with the same odometry used by the driver. */
internal class TeleOpVision(private val camera: SnapScriptVision?) {
    private val fusion = VisionOdometryFusion()
    var frame = NO_CAMERA_FRAME
        private set
    var odometryFieldPose = RobotPose(0.0, 0.0, 0.0)
        private set
    var fusedFieldPose = odometryFieldPose
        private set
    val poseForAim: RobotPose? get() = fusion.poseForAim

    fun start() { camera?.start() }
    fun stop() { camera?.stop() }
    fun reset() = fusion.reset()

    fun update(pose: Pose, sampleMillis: Double, projectForAim: Boolean, odometryReady: Boolean = true) {
        val heading = Math.toRadians(HiveVisionTuning.odometryStartHeadingDegrees)
        val x = pose.x() * METERS_PER_INCH
        val y = pose.y() * METERS_PER_INCH
        val fieldHeading = heading + pose.heading()
        val odometry = RobotPose(
            HiveVisionTuning.odometryStartXInches * METERS_PER_INCH + cos(heading) * x - sin(heading) * y,
            HiveVisionTuning.odometryStartYInches * METERS_PER_INCH + sin(heading) * x + cos(heading) * y,
            atan2(sin(fieldHeading), cos(fieldHeading))
        )
        val validOdometry = odometry.takeIf { odometryReady && it.isFinite() }
        if (validOdometry != null) odometryFieldPose = validOdometry
        val sample = camera?.read() ?: NO_CAMERA_FRAME
        val packet = sample.packet
        val captureMillis = sample.captureMillis
        val uncertaintyMillis = sample.uncertaintyMillis
        val timed = if (packet != null && captureMillis != null && uncertaintyMillis != null) {
            TimedVisionPose(packet.robot, captureMillis, packet.cameraEntryMillis, uncertaintyMillis, sample.receivedMillis)
        } else null
        fusedFieldPose = fusion.update(
            sampleMillis, validOdometry, timed, HiveVisionTuning.fusionGain,
            projectForAim, SnapScriptBridge.monotonicMillis()
        )
        frame = fusion.rejection?.let { sample.copy(status = it) } ?: sample
    }

    private companion object {
        const val METERS_PER_INCH = 0.0254
        val NO_CAMERA_FRAME = SnapVisionFrame(status = "Configure USB camera as limelight")
    }
}
