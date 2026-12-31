package org.firstinspires.ftc.teamcode.vision

import com.qualcomm.hardware.limelightvision.Limelight3A
import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit

data class VisionFrame(
    val estimate: HivePoseEstimate?,
    val seenIds: List<Int>,
    val ageMillis: Long,
    val status: String
)

/** Camera position in a robot frame with +X forward, +Y left, +Z up. */
@Configurable
object HiveCameraMount {
    // Top Level.step, measured in the wheel plane. The lens is forward at turret zero.
    internal const val PIVOT_FORWARD_METERS = 0.024101
    internal const val LENS_RADIUS_METERS = 0.110290
    @JvmField var configured = true
    @JvmField var forwardInches = (PIVOT_FORWARD_METERS + LENS_RADIUS_METERS) / METERS_PER_INCH
    @JvmField var leftInches = 0.0
    @JvmField var heightInches = 299.853 / 25.4
    @JvmField var yawLeftDegrees = 0.0
    @JvmField var pitchUpDegrees = 50.0
    @JvmField var rollDegrees = 0.0

    private val levelForwardCamera = Mat3.rows(
        0.0, 0.0, 1.0,
        -1.0, 0.0, 0.0,
        0.0, -1.0, 0.0
    )

    fun robotToCamera(): Transform3 {
        val rotation = Mat3.rotZ(Math.toRadians(yawLeftDegrees)) *
            Mat3.rotY(-Math.toRadians(pitchUpDegrees)) *
            levelForwardCamera * Mat3.rotZ(Math.toRadians(rollDegrees))
        return Transform3(Vec3(forwardInches, leftInches, heightInches) * METERS_PER_INCH, rotation)
    }
}

/** Reads compact camera-to-tag poses; no static Limelight field map is involved. */
class LimelightHiveLocalizer(private val camera: Limelight3A) {
    private val solver = HivePoseSolver()
    private var previousCaptureNanos: Long? = null
    private var previousFrame = VisionFrame(null, emptyList(), 0, "Waiting for camera")

    fun start(pipeline: Int = 0) {
        camera.pipelineSwitch(pipeline)
        camera.setPollRateHz(50)
        camera.start()
    }

    fun stop() = camera.stop()

    fun read(): VisionFrame {
        if (!HiveCameraMount.configured) return VisionFrame(null, emptyList(), 0, "Set HIVE camera mount in Panels")
        val result = camera.latestResult ?: return VisionFrame(null, emptyList(), 0, "No camera result")
        val age = result.staleness
        if (age > 250) return VisionFrame(null, emptyList(), age, "Stale camera frame")
        if (!result.isValid) return VisionFrame(null, emptyList(), age, "No valid targets")
        val capture = result.controlHubTimeStampNanos
        if (capture == previousCaptureNanos) return previousFrame.copy(ageMillis = age)
        val robotToCamera = HiveCameraMount.robotToCamera()
        val observations = ArrayList<TagObservation>()
        val ids = ArrayList<Int>()
        for (detection in result.fiducialResults) {
            val id = detection.fiducialId
            if (!HiveFieldModel.isRed(id) && !HiveFieldModel.isBlue(id)) continue
            val pose = detection.cameraPoseTargetSpace ?: continue
            val p = pose.position.toUnit(DistanceUnit.METER)
            val position = Vec3(p.x, p.y, p.z)
            // SDK 12 reports a zero pose when c6c_ts is missing.
            if (!position.isFinite() || position.norm() < .05) continue
            val orientation = pose.orientation
            val yaw = orientation.getYaw(AngleUnit.RADIANS)
            val pitch = orientation.getPitch(AngleUnit.RADIANS)
            val roll = orientation.getRoll(AngleUnit.RADIANS)
            if (!yaw.isFinite() || !pitch.isFinite() || !roll.isFinite()) continue
            val tagToCamera = Transform3(position, Mat3.yawPitchRoll(yaw, pitch, roll))
            observations.add(TagObservation(id, robotToCamera * tagToCamera.inverse()))
            ids.add(id)
        }
        val estimate = solver.solve(observations)
        val status = when {
            estimate != null -> "OK"
            observations.isEmpty() -> "No usable HIVE tags"
            else -> "Geometry did not fit"
        }
        previousFrame = VisionFrame(estimate, ids, age, status)
        previousCaptureNanos = capture
        return previousFrame
    }
}
