package org.firstinspires.ftc.teamcode.teleop.vision

import org.firstinspires.ftc.teamcode.wrapAngle
import com.pedropathing.math.Pose
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.vision.*
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.cos
import kotlin.math.sin

/** Sample SnapScript once per control frame and project it against the driver's odometry. */
internal class TeleOpVision(
    private val camera: SnapScriptVision?,
    /** The HIVE behind [redBearing]. TeleOp follows red. The backup autos follow their own alliance's. */
    private val color: HiveColor = HiveColor.RED,
    private val clockMillis: () -> Double = { SnapScriptBridge.monotonicMillis() }
) {
    private val fusion = VisionOdometryFusion(autoAlign = HiveVisionTuning.odometryStartXInches == 0.0 &&
        HiveVisionTuning.odometryStartYInches == 0.0 && HiveVisionTuning.odometryStartHeadingDegrees == 0.0)
    private var pinpointReady = false
    private var belowFloor = false
    private val redTip = HiveTipMemory(red = true)
    private val blueTip = HiveTipMemory(red = false)
    // The standalone diagnostic and fixed-camera mode require mechanical center.
    private var turretYaw: Double? = 0.0

    val plotFrame get() = if (localizationPaused || belowFloor || fusion.rejection != null) NO_CAMERA_FRAME else frame
    // Track one point in Pinpoint coordinates. A change in field alignment
    // must never switch the turret between two different bearing estimates.
    private data class Sight(val entry: Double, val received: Double, val audience: Boolean,
                             val x: Double, val y: Double)
    private var previousSight: Sight? = null
    private var tracked: Sight? = null
    /** Which raised CELL [redBearing] points at, or null without a confirmed one. */
    val trackedAudienceSide: Boolean? get() = tracked?.audience
    private fun angleOf(packet: SnapScriptPacket?) = if (color == HiveColor.RED) packet?.redAngle else packet?.blueAngle
    var redUsingMemory = false
        private set
    private val redCenter = HiveFieldModel.cellCenters(color == HiveColor.RED, 0.0).let { (a, b) -> (a + b) * .5 }
    val redCenterBearing: Double?
        get() {
            if (!pinpointReady || !fusion.alignedToCamera || turretYaw == null) return null
            val pose = fusedFieldPose
            val dx = redCenter.x - pose.xMeters - HiveCameraMount.PIVOT_FORWARD_METERS * cos(pose.headingRadians)
            val dy = redCenter.y - pose.yMeters - HiveCameraMount.PIVOT_FORWARD_METERS * sin(pose.headingRadians)
            return if (hypot(dx, dy) < .15) null else wrapAngle(atan2(dy, dx) - pose.headingRadians)
        }

    var redBearing: Double? = null
        private set

    private fun clearRedAim() {
        previousSight = null
        tracked = null
        redUsingMemory = false
        redBearing = null
    }

    fun setTurretYaw(radians: Double?) {
        turretYaw = radians
        if (radians == null) {
            clearRedAim()
            localizationPaused = true
        }
    }

    fun addTelemetry(telemetry: Telemetry) {
        if (belowFloor) {
            telemetry.addData("Camera mount", "Estimated below floor, check orientation")
        }
        telemetry.addData("Red HIVE", redTip.label())
        telemetry.addData("Blue HIVE", blueTip.label())
        telemetry.addData("Field (in, deg)", "%s | %.1f / %.1f / %.1f",
            when {
                !pinpointReady -> "Pinpoint unavailable"
                fusion.alignedToCamera -> "Fused"
                else -> "Pinpoint only"
            },
            fusedFieldPose.xMeters / METERS_PER_INCH, fusedFieldPose.yMeters / METERS_PER_INCH,
            Math.toDegrees(fusedFieldPose.headingRadians))
    }

    var frame = NO_CAMERA_FRAME
        private set
    var odometryFieldPose = RobotPose(0.0, 0.0, 0.0)
        private set
    var fusedFieldPose = odometryFieldPose
        private set
    val poseForAim: RobotPose? get() = if (localizationPaused) null else fusion.poseForAim

    private var resumeCaptureMillis = Double.NEGATIVE_INFINITY
    var localizationPaused = false
        private set

    fun pauseLocalization(durationMillis: Long) {
        previousSight = null
        resumeCaptureMillis = clockMillis() + durationMillis
        localizationPaused = true
    }

    fun start() { camera?.start() }
    fun stop() { camera?.stop() }
    fun reset() {
        fusion.reset()
        pinpointReady = false
        belowFloor = false
        clearRedAim()
        redTip.reset()
        blueTip.reset()
        resumeCaptureMillis = Double.NEGATIVE_INFINITY
        localizationPaused = false
        frame = NO_CAMERA_FRAME
    }

    fun update(pose: Pose, sampleMillis: Double, projectForAim: Boolean, odometryReady: Boolean = true) {
        val odometry = if (odometryReady) pose.inField().takeIf { it.isFinite() } else null
        pinpointReady = odometry != null
        if (odometry != null) odometryFieldPose = odometry
        val raw = camera?.read() ?: NO_CAMERA_FRAME
        val now = clockMillis()
        val yaw = turretYaw
        val packet = raw.packet
        val sample = if (packet != null && yaw != null && yaw != 0.0)
            raw.copy(packet = packet.atTurretYaw(yaw)) else raw
        val timed = sample.timedPose
        // Match the desktop solver's 2 cm below-floor sanity threshold.
        belowFloor = packet != null && packet.camera.z < -0.02
        // A tip doesn't need capture-time interpolation. Use receipt age so 8 Hz
        // video with ~164 ms processing doesn't blink stale between valid frames.
        val fresh = now - sample.receivedMillis in 0.0..250.0
        redTip.observe(if (fresh) packet?.redAngle else null)
        blueTip.observe(if (fresh) packet?.blueAngle else null)
        // An old camera frame can arrive after the servos have settled. Require the
        // entire capture-time uncertainty interval to be past the last move.
        localizationPaused = yaw == null || now < resumeCaptureMillis ||
            (timed != null && timed.captureMillis - timed.uncertaintyMillis < resumeCaptureMillis)
        fusedFieldPose = fusion.update(
            sampleMillis, odometry, timed.takeUnless { localizationPaused || belowFloor }, HiveVisionTuning.fusionGain,
            projectForAim, now, correctHeading = yaw == 0.0 || !fusion.alignedToCamera
        )
        val upper = if (fresh) angleOf(packet)?.let { HiveAutoAim.upperLip(color, it) } else null
        val timingUnknown = timed == null || timed.uncertaintyMillis > HiveVisionTuning.maxClockUncertaintyMs
        val capture = if (timingUnknown) {
            // Without sync, drain buffered frames and use receipt-time odometry.
            if (sample.receivedMillis >= resumeCaptureMillis + 250.0) fusion.odometryAt(sample.receivedMillis) else null
        } else if (timed.timingError(now) == null) fusion.odometryAt(timed.captureMillis) else null
        if (odometry == null || yaw == null || (fresh && angleOf(packet) != null && upper == null)) {
            clearRedAim()
        } else {
            if (upper != null && packet != null) {
                if (tracked?.audience?.let { it != upper.audienceSide } == true) clearRedAim()
                if (!localizationPaused && !belowFloor && capture != null) {
                    observeRed(packet, upper, sample.receivedMillis, capture, yaw)
                }
            }
            // Losing all tags does not move the cell. Keep projecting the last
            // confirmed point with Pinpoint until we have evidence it changed.
            redUsingMemory = tracked != null && upper == null
            redBearing = tracked?.let {
                val dx = it.x - odometry.xMeters - HiveCameraMount.PIVOT_FORWARD_METERS * cos(odometry.headingRadians)
                val dy = it.y - odometry.yMeters - HiveCameraMount.PIVOT_FORWARD_METERS * sin(odometry.headingRadians)
                if (hypot(dx, dy) >= .15) wrapAngle(atan2(dy, dx) - odometry.headingRadians) else null
            }
        }
        frame = when {
            yaw == null -> sample.copy(status = "Turret angle unknown, Pinpoint only")
            localizationPaused && (timed == null || timed.timingError(now) != null) ->
                sample.copy(packet = null, status = "Turret settling, waiting for a fresh HIVE tip")
            localizationPaused -> sample.copy(status = "Turret settling, using odometry and HIVE tip only")
            belowFloor -> sample.copy(status = "Camera below floor, check mount orientation")
            fusion.rejection != null -> sample.copy(status = checkNotNull(fusion.rejection))
            else -> sample
        }
    }

    private fun observeRed(packet: SnapScriptPacket, upper: HiveAimTarget, received: Double,
                           capture: RobotPose, servoYaw: Double) {
        val prior = previousSight
        if (prior != null && packet.cameraEntryMillis <= prior.entry) return
        val dx = upper.point.x - packet.camera.x
        val dy = upper.point.y - packet.camera.y
        val yaw = packet.robot.headingRadians // Raw decode, before chassis compensation.
        val forward = cos(yaw) * dx + sin(yaw) * dy + HiveCameraMount.LENS_RADIUS_METERS
        val left = cos(yaw) * dy - sin(yaw) * dx
        if (forward < .15 || abs(left) > forward) return
        val axis = capture.headingRadians + servoYaw
        val x = capture.xMeters + HiveCameraMount.PIVOT_FORWARD_METERS * cos(capture.headingRadians) +
            forward * cos(axis) - left * sin(axis)
        val y = capture.yMeters + HiveCameraMount.PIVOT_FORWARD_METERS * sin(capture.headingRadians) +
            forward * sin(axis) + left * cos(axis)
        val sight = Sight(packet.cameraEntryMillis, received, upper.audienceSide, x, y)
        previousSight = sight
        val old = tracked
        // Require independent agreement for acquisition and large corrections.
        val close = old != null && hypot(x - old.x, y - old.y) < .08
        if (!close && (prior == null || received - prior.received !in 1.0..500.0 ||
                prior.audience != sight.audience || hypot(x - prior.x, y - prior.y) > .10)) return
        tracked = if (old == null) sight else sight.copy(
            x = old.x + .25 * (x - old.x), y = old.y + .25 * (y - old.y))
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
