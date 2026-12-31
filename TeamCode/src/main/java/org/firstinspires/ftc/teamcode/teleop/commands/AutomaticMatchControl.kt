package org.firstinspires.ftc.teamcode.teleop.commands

import org.firstinspires.ftc.teamcode.wrapAngle
import org.firstinspires.ftc.teamcode.teleop.controls.readTurretCalibration
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.LauncherGeometry
import org.firstinspires.ftc.teamcode.teleop.controls.PressEdge
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.firstinspires.ftc.teamcode.teleop.controls.TurretControl
import org.firstinspires.ftc.teamcode.teleop.controls.TURRET_TRAVEL
import org.firstinspires.ftc.teamcode.teleop.controls.MovingShot
import org.firstinspires.ftc.teamcode.teleop.controls.solveMovingShot
import org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim
import org.firstinspires.ftc.teamcode.teleop.vision.HiveColor
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.vision.HiveCameraMount
import kotlin.math.abs
import kotlin.math.expm1
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

// Integrate a first-order yaw response over the estimated servo lag. Pinpoint
// reports CCW radians/s while positive drive power turns the chassis clockwise.
internal object TurretLead {
    private const val LOOKAHEAD = 0.070
    private const val TURN_RESPONSE = 0.22 // Simulator estimate, seconds
    private const val MAX_YAW_RATE = 82.55 / 14.0 // Forward in/s divided by estimated turn radius
    private val measuredSeconds = -TURN_RESPONSE * expm1(-LOOKAHEAD / TURN_RESPONSE)

    fun degrees(clockwisePower: Double, omega: Double): Double {
        if (!omega.isFinite() || !clockwisePower.isFinite()) return 0.0
        val requested = if (abs(clockwisePower) > 0.045) clockwisePower * MAX_YAW_RATE else 0.0
        val predicted = requested * (LOOKAHEAD - measuredSeconds) - omega * measuredSeconds
        return Math.toDegrees(predicted).coerceIn(-20.0, 20.0)
    }
}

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
    private val calibration = readTurretCalibration()
    private val control = TurretControl(calibration)
    private val leftSign = Tuning.turretLeftSign
    private val rightSign = Tuning.turretRightSign
    private var red = false
    private val alliance = PressEdge()
    private var nowMs = 0L
    var pinpointReady = false
        private set
    private var cancelled = false
    private var turretPosition: Double? = null
    private var targetDegrees: Double? = null
    private var shot: MovingShot? = null
    private var motionStatus = ""
    private var status = "Waiting for a shot target"

    init { turret?.stop() }

    private var trackingRed = false
    private var filteredBearing: Double? = null
    private var searchDirection = 1.0
    private var searchGoal: Double? = null
    private var previousAimMs: Long? = null

    fun trackRedHive() {
        vision.setTurretYaw(null)
        trackingRed = true
        filteredBearing = null
        searchGoal = null
        previousAimMs = null
    }

    private var clockwisePower = 0.0
    private var leadDegrees = 0.0

    fun sample(nowMs: Long, clockwisePower: Double = 0.0) {
        this.nowMs = nowMs
        this.clockwisePower = clockwisePower
    }

    fun samplePinpointReady(streamReady: Boolean? = null): Boolean {
        pinpointReady = streamReady ?: (pinpoint.deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY)
        return pinpointReady
    }

    // Move slowly between views, then give the camera time for two clean frames.
    private fun search(dt: Double): Double {
        val last = control.lastPosition ?: return 0.0
        val current = (last - .5) * TURRET_TRAVEL
        if (searchGoal == null && nowMs >= control.settledAt + 700L) {
            if (current >= calibration.maxDegrees - .25) searchDirection = -1.0
            if (current <= calibration.minDegrees + .25) searchDirection = 1.0
            searchGoal = (current + searchDirection * 15.0).coerceIn(calibration.minDegrees, calibration.maxDegrees)
        }
        val delta = (searchGoal ?: return current) - current
        if (abs(delta) <= .25) {
            searchGoal = null
            return current
        }
        return current + delta.coerceIn(-60.0 * dt, 60.0 * dt)
    }

    fun update(g1: ControlSnapshot, shooting: Boolean, feedReady: Boolean, blockerSeconds: Double): Double {
        if (alliance.sample(g1.dpad_left)) red = !red
        val release = Tuning.releaseSeconds
        motionStatus = ""
        cancelled = g1.a
        shot = if (!trackingRed && shooting && !cancelled) solveShot(blockerSeconds + release) else null
        val center = !trackingRed && !shooting && !cancelled
        val heading = localizer.pose().heading()
        val cell = if (trackingRed && pinpointReady && !cancelled && heading.isFinite() &&
            Tuning.launcherYawDegrees.isFinite()) vision.redBearing else null
        val bearing = cell ?: if (trackingRed && !cancelled && pinpointReady) vision.redCenterBearing else null
        val dt = (nowMs - (previousAimMs ?: nowMs)).coerceIn(0, 25) / 1000.0
        previousAimMs = nowMs
        if (bearing != null && heading.isFinite() && Tuning.launcherYawDegrees.isFinite()) {
            searchGoal = null
            // Smooth only the target direction. Chassis counter-rotation and
            // driver lead stay outside this filter so turns are compensated immediately.
            val previous = filteredBearing ?: heading + Math.toRadians(((control.lastPosition ?: .5) - .5) * TURRET_TRAVEL)
            val delta = wrapAngle(heading + bearing - Math.toRadians(Tuning.launcherYawDegrees) - previous)
            val maxStep = Math.toRadians(150.0) * dt
            filteredBearing = wrapAngle(previous + (delta * -expm1(-dt / .055)).coerceIn(-maxStep, maxStep))
        } else filteredBearing = null
        val reference = filteredBearing
        leadDegrees = if (reference != null)
            TurretLead.degrees(clockwisePower, localizer.state().velocity().omega) else 0.0
        val error = if (reference != null && pinpointReady && heading.isFinite())
            Math.toDegrees(wrapAngle(reference - heading + Math.toRadians(leadDegrees))) else null
        val last = control.lastPosition
        targetDegrees = when {
            trackingRed && (!calibration.valid || !pinpointReady || !heading.isFinite() || cancelled) -> null
            trackingRed && error == null -> search(dt)
            // Avoid sweeping between stops on noisy readings directly behind the robot.
            trackingRed && error != null && abs(error) > 177.0 && last != null && last != 0.5 ->
                if (last < 0.5) calibration.minDegrees else calibration.maxDegrees
            trackingRed -> error?.coerceIn(calibration.minDegrees, calibration.maxDegrees)
            center -> 0.0
            else -> shot?.turretDegrees?.let(control::bearing)
        }
        val signsValid = TurretHardware.validSigns(leftSign, rightSign)
        turretPosition = when {
            turret == null || !signsValid || cancelled -> null
            trackingRed && targetDegrees == 0.0 -> calibration.position(0.0)
            // Idle must return exactly to center, even inside the tracking tolerance.
            trackingRed -> control.target(targetDegrees, tolerance = 0.25)
            center -> calibration.position(0.0)
            else -> control.target(targetDegrees)
        }
        val aligned = control.ready(turretPosition, nowMs) && vision.poseForAim != null

        // Aim is advisory. The shooter and the committed blocker delay own feed timing.
        status = when {
            turret == null || !signsValid -> "Configure both positional turret servos and directions"
            !calibration.valid -> "Check turret limits and full travel time"
            cancelled -> "Turret released"
            trackingRed && (!pinpointReady || !heading.isFinite()) -> "Waiting for Pinpoint READY"
            trackingRed && error == null -> "Searching for red HIVE"
            trackingRed && error != targetDegrees -> "Bearing outside turret travel"
            trackingRed && cell == null -> "Acquiring red HIVE · lip unconfirmed"
            bearing != null && vision.redUsingMemory -> "Pinpoint only · last confirmed red lip"
            bearing != null -> "Tracking raised red front lip with Pinpoint"
            dryAim && shooting -> "Dry aim, shooter and feed disabled"
            !shooting -> if (pollen.full) "Storage full" else "Ready for intake or shoot"
            !pinpointReady -> "Waiting for Pinpoint READY"
            targetDegrees == null -> motionStatus.ifEmpty { "Waiting for a fresh upper HIVE target" }
            turretPosition == null -> "Turret target outside travel"
            !aligned -> "Turret moving or waiting for a fresh camera pose"
            else -> "Turret aligned"
        }
        return when {
            g1.a -> 0.0
            !shooting && g1.left_trigger > 0.05 -> -g1.left_trigger.toDouble()
            g1.right_trigger > 0.05 && (shooting || !pollen.full) -> g1.right_trigger.toDouble()
            shooting && feedReady && !dryAim -> 1.0
            else -> 0.0
        }
    }

    private fun solveShot(releaseDelaySeconds: Double): MovingShot? {
        if (!pinpointReady || !HiveCameraMount.configured) return null
        // During travel only the HIVE tip comes from the camera. The last accepted
        // localization continues to advance with Pinpoint until a clean frame arrives.
        val pose = vision.fusedFieldPose
        val projected = vision.poseForAim
        if (projected == null && !vision.localizationPaused) return null
        val packet = vision.frame.packet ?: return null
        val tip = (if (red) packet.redAngle else packet.blueAngle) ?: return null
        val target = HiveAutoAim.upperLip(if (red) HiveColor.RED else HiveColor.BLUE, tip) ?: return null
        if (projected != null) {
            val yawDifference = pose.headingRadians - projected.headingRadians
            if (hypot(pose.xMeters - projected.xMeters, pose.yMeters - projected.yMeters) > 0.30 ||
                abs(wrapAngle(yawDifference)) > Math.toRadians(10.0)) return null
        }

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

    fun write() {
        if (cancelled && control.lastPosition != null) return stop()
        val position = turretPosition ?: return
        if (position == control.lastPosition) return
        // Increasing the paired servo command turns clockwise on Sideswipe.
        // Keep the controller and camera in CCW angles and invert only at PWM output.
        turret?.write(1.0 - position, leftSign, rightSign) ?: return
        val delay = control.committed(position, clockMillis())
        vision.setTurretYaw(Math.toRadians((position - 0.5) * TURRET_TRAVEL))
        vision.pauseLocalization(delay)
    }

    fun stop() {
        turretPosition = null
        vision.setTurretYaw(null)
        control.reset()
        turret?.stop()
    }

    fun addTelemetry(telemetry: Telemetry, detailed: Boolean) {
        telemetry.addData("Turret aim", if (trackingRed) status else "${if (red) "RED" else "BLUE"}: $status")
        if (!detailed) return
        telemetry.addData("Turret command / target (deg)", "%s / %s", control.lastPosition?.let { (it - 0.5) * TURRET_TRAVEL }, targetDegrees)
        if (trackingRed) telemetry.addData("Turret lead (deg)", "%.2f", leadDegrees)
        telemetry.addData("Estimated turret travel left (ms)", (control.settledAt - nowMs).coerceAtLeast(0))
        telemetry.addData("Shot distance (in)", shot?.launchRelativeDistanceMeters?.div(METERS_PER_INCH))
        telemetry.addData("Predicted flight time (s)", shot?.flightSeconds)
    }

    private companion object { const val METERS_PER_INCH = 0.0254 }
}
