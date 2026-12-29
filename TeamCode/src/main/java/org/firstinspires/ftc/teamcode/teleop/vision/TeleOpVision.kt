package org.firstinspires.ftc.teamcode.teleop.vision

import org.firstinspires.ftc.teamcode.wrapAngle
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.vision.*
import kotlin.math.cos
import kotlin.math.sin

/** Sample SnapScript once per control frame and project it against the driver's odometry. */
internal class TeleOpVision(
    private val camera: SnapScriptVision?,
    private val clockMillis: () -> Double = { SnapScriptBridge.monotonicMillis() }
) {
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
        val odometry = if (odometryReady) pose.inField().takeIf { it.isFinite() } else null
        if (odometry != null) odometryFieldPose = odometry
        val sample = camera?.read() ?: NO_CAMERA_FRAME
        fusedFieldPose = fusion.update(
            sampleMillis, odometry, sample.timedPose, HiveVisionTuning.fusionGain,
            projectForAim, clockMillis()
        )
        frame = fusion.rejection?.let { sample.copy(status = it) } ?: sample
    }

    private fun Pose.inField(): RobotPose {
        val origin = Math.toRadians(HiveVisionTuning.odometryStartHeadingDegrees)
        val c = cos(origin)
        val s = sin(origin)
        val x = x() * METERS_PER_INCH
        val y = y() * METERS_PER_INCH
        return RobotPose(
            HiveVisionTuning.odometryStartXInches * METERS_PER_INCH + c * x - s * y,
            HiveVisionTuning.odometryStartYInches * METERS_PER_INCH + s * x + c * y,
            wrapAngle(origin + heading())
        )
    }

    private companion object {
        val NO_CAMERA_FRAME = SnapVisionFrame(status = "Configure USB camera as limelight")
    }
}
