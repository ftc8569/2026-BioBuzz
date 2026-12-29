package org.firstinspires.ftc.teamcode.teleop.commands

import org.firstinspires.ftc.teamcode.teleop.controls.readTurretCalibration
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.LauncherGeometry
import org.firstinspires.ftc.teamcode.teleop.controls.MatchFireGate
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.firstinspires.ftc.teamcode.teleop.controls.TurretControl
import org.firstinspires.ftc.teamcode.teleop.controls.MovingShot
import org.firstinspires.ftc.teamcode.teleop.controls.solveMovingShot
import org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim
import org.firstinspires.ftc.teamcode.teleop.vision.HiveColor
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.vision.HiveCameraMount
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

internal class AutomaticMatchControl(
    hardwareMap: HardwareMap,
    private val localizer: SnapshotLocalizer,
    private val vision: TeleOpVision,
    private val pollen: PollenSensors,
    private val clockMillis: () -> Long = { System.nanoTime() / 1_000_000 }
) {
    val dryAim = Tuning.dryAim
    private val pinpoint = hardwareMap.get(GoBildaPinpointDriver::class.java, "pinpoint")
    private val turret = TurretHardware.find(hardwareMap)
    private val control = TurretControl { nowMs }
    private val gate = MatchFireGate()
    private val calibration = readTurretCalibration()
    private val leftSign = Tuning.turretLeftSign
    private val rightSign = Tuning.turretRightSign
    private var red = false
    private var previousAlliance = false
    private var previousCenter = false
    private var nowMs = 0L
    var pinpointReady = false
        private set
    private var turretPower = 0.0
    private var targetDegrees: Double? = null
    private var shot: MovingShot? = null
    private var motionStatus = ""
    private var lastPollenAtMs: Long? = null
    private var rollerStartedAtMs: Long? = null
    private var pulseSeconds = 0.0
    private var status = "Center turret with gamepad 2 X"
    var feed = false
        private set

    init { turret?.stop() }

    fun sample(nowMs: Long) {
        this.nowMs = nowMs
        turret?.sample()
    }

    fun samplePinpointReady(): Boolean {
        pinpointReady = pinpoint.deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY
        return pinpointReady
    }

    fun update(
        g1: ControlSnapshot, g2: ControlSnapshot, shooting: Boolean, targetRpm: Double,
        atSpeed: Boolean, blockerSeconds: Double, blockerClosed: Boolean
    ): Double {
        if (g1.dpad_left && !previousAlliance) red = !red
        previousAlliance = g1.dpad_left
        val reference = g2.x && !previousCenter && !g1.right_bumper
        previousCenter = g2.x
        if (reference && turret != null) control.center(turret.ticks)

        val started = rollerStartedAtMs
        val pulseComplete = started != null && nowMs - started >= pulseSeconds * 1000.0
        val release = Tuning.releaseSeconds
        val releaseValid = release.isFinite() && release > 0.0 && release <= 1.0
        val remainingRelease = if (started == null) release else
            (pulseSeconds - (nowMs - started) / 1000.0).coerceAtLeast(0.0)
        motionStatus = ""
        shot = if (shooting) solveShot(blockerSeconds + remainingRelease) else null
        targetDegrees = shot?.turretDegrees
        val signsValid = (leftSign == 1 || leftSign == -1) && (rightSign == 1 || rightSign == -1)
        turretPower = if (turret != null && signsValid) control.track(turret.ticks, targetDegrees, calibration) else 0.0

        val range = shot?.launchRelativeDistanceMeters?.div(METERS_PER_INCH)
        val calibratedRpm = Tuning.shotCalibrationRpm
        val rpmMatches = calibratedRpm > 0.0 && abs(targetRpm - calibratedRpm) <= 0.5
        val inRange = range != null && Tuning.minShotDistanceInches.isFinite() &&
            Tuning.maxShotDistanceInches.isFinite() && Tuning.minShotDistanceInches > 0.0 &&
            Tuning.maxShotDistanceInches > Tuning.minShotDistanceInches &&
            range in Tuning.minShotDistanceInches..Tuning.maxShotDistanceInches
        // Bridge gaps between sensors only for the ball already being transferred.
        val detected = pollen.occupied > 0
        val pollenAvailable = detected || (feed && lastPollenAtMs?.let { nowMs - it <= 300 } == true)
        // A delayed close command must reach the servo before another shot can qualify.
        val blockerReady = feed || blockerClosed
        status = when {
            turret == null || !signsValid -> "Configure both CR turret servos and motor directions"
            control.angle(turret.ticks, calibration) == null -> "Calibrate and center turret (G2 X)"
            control.faulted -> "Turret encoder motion fault; recenter after checking feedback"
            !pollen.installed -> "Configure pollen1 through pollen3"
            !pollen.sampled -> "Waiting for stable pollen readings"
            !shooting -> if (pollen.full) "Storage full" else "Ready for intake or shoot"
            !pinpointReady -> "Waiting for Pinpoint READY"
            targetDegrees == null -> motionStatus.ifEmpty { "Waiting for a fresh upper HIVE target" }
            dryAim -> "Dry aim; shooter and feed disabled"
            !rpmMatches -> "Set the calibrated shot RPM ($calibratedRpm)"
            !inRange -> "Outside calibrated shot range"
            !control.ready -> "Waiting for turret alignment or target within travel"
            !atSpeed -> "Waiting for flywheel RPM"
            !releaseValid -> "Set measured roller-to-release time (up to 1 second)"
            pulseComplete -> "Shot pulse complete; qualifying next shot"
            !blockerReady -> "Waiting for confirmed blocker close"
            !pollenAvailable -> "No detected pollen"
            else -> "Ready to feed"
        }
        feed = gate.update(
            !dryAim && !g1.a && shooting && !pulseComplete && releaseValid &&
                atSpeed && rpmMatches && inRange && turret != null && signsValid &&
                control.ready && pollen.sampled && pollenAvailable && blockerReady, nowMs
        )
        if (feed) {
            if (detected) lastPollenAtMs = nowMs
            if (rollerStartedAtMs == null) pulseSeconds = release
        } else {
            rollerStartedAtMs = null
            lastPollenAtMs = null
        }
        return when {
            g1.a -> 0.0
            feed -> 1.0
            !shooting && g1.left_trigger > 0.05 -> -g1.left_trigger.toDouble()
            g1.right_trigger > 0.05 && (shooting || !pollen.full) -> 1.0
            else -> 0.0
        }
    }

    private fun solveShot(releaseDelaySeconds: Double): MovingShot? {
        if (!pinpointReady || !HiveCameraMount.configured) return null
        val projected = vision.poseForAim ?: return null
        val packet = vision.frame.packet ?: return null
        val tip = (if (red) packet.redAngle else packet.blueAngle) ?: return null
        val target = HiveAutoAim.upperCell(if (red) HiveColor.RED else HiveColor.BLUE, tip) ?: return null
        val pose = vision.fusedFieldPose
        val yawDifference = pose.headingRadians - projected.headingRadians
        if (hypot(pose.xMeters - projected.xMeters, pose.yMeters - projected.yMeters) > 0.30 ||
            abs(atan2(sin(yawDifference), cos(yawDifference))) > Math.toRadians(10.0)) return null

        val state = localizer.state()
        val velocity = state.velocity()
        val speed = hypot(velocity.vx, velocity.vy)
        val turnRate = abs(Math.toDegrees(velocity.omega))
        val flight = Tuning.flightSeconds
        val reference = Tuning.flightReferenceDistanceInches
        val horizontalSpeed = if (flight.isFinite() && flight > 0.0 && reference.isFinite() && reference > 0.0)
            (reference * METERS_PER_INCH / flight).takeIf { it.isFinite() && it > 0.0 } else null
        val speedLimit = Tuning.maxShotSpeedInchesPerSecond
        val turnLimit = Tuning.maxShotTurnDegreesPerSecond
        if (!releaseDelaySeconds.isFinite() || releaseDelaySeconds < 0.0 || !speed.isFinite() || !turnRate.isFinite() ||
            !speedLimit.isFinite() || !turnLimit.isFinite() || speedLimit < 0.0 || turnLimit < 0.0) return null
        if (horizontalSpeed == null && (speed > 0.5 || turnRate > 1.0)) {
            motionStatus = "Measure flight time and distance for moving shots"
            return null
        }
        if (speed > speedLimit || turnRate > turnLimit) {
            motionStatus = "Above calibrated shot speed or turn limit"
            return null
        }

        // Rotate Pinpoint's local field velocity into the fused field axes.
        val alignment = pose.headingRadians - state.pose().heading()
        val c = cos(alignment)
        val s = sin(alignment)
        val vx = (c * velocity.vx - s * velocity.vy) * METERS_PER_INCH
        val vy = (s * velocity.vx + c * velocity.vy) * METERS_PER_INCH
        val launcher = LauncherGeometry(
            Tuning.launcherForwardInches * METERS_PER_INCH,
            Tuning.launcherLeftInches * METERS_PER_INCH,
            Math.toRadians(Tuning.launcherYawDegrees)
        )
        return solveMovingShot(target.point, pose, vx, vy, velocity.omega, launcher,
            releaseDelaySeconds, horizontalSpeed).also {
            if (it == null) motionStatus = "No valid moving-shot intercept"
        }
    }

    fun recordRollerCommit(power: Double) {
        if (feed && power > 0.0 && rollerStartedAtMs == null) rollerStartedAtMs = clockMillis()
    }

    fun write() { turret?.write(turretPower, leftSign, rightSign) }
    fun stop() { turret?.stop() }

    fun addTelemetry(telemetry: Telemetry, detailed: Boolean) {
        telemetry.addData("Automatic TeleOp", "${if (red) "RED" else "BLUE"}: $status")
        if (!detailed) return
        telemetry.addData("Turret actual / target (deg)", "%s / %s",
            turret?.let { control.angle(it.ticks, calibration) }, targetDegrees)
        telemetry.addData("Shot distance (in)", shot?.launchRelativeDistanceMeters?.div(METERS_PER_INCH))
        telemetry.addData("Predicted flight time (s)", shot?.flightSeconds)
        telemetry.addData("Shot gate qualified", feed)
        telemetry.addData("Roller pulse active", rollerStartedAtMs != null)
    }

    private companion object { const val METERS_PER_INCH = 0.0254 }
}
