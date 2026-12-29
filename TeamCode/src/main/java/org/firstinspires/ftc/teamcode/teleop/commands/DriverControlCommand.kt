package org.firstinspires.ftc.teamcode.teleop.commands

import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import com.pedropathing.math.Pose
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.ShootingDriveHold
import org.firstinspires.ftc.teamcode.teleop.vision.HiveAimRequest
import org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim
import org.firstinspires.ftc.teamcode.teleop.vision.PedroHiveHeadingLock
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog
import org.firstinspires.ftc.teamcode.autodog.DrivePower
import org.firstinspires.ftc.teamcode.autodog.driveChase
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.sign

/**
 * Selects manual drive, a saved bearing, HIVE tracking, stationary shooting hold, or Auto Dog
 * ball chasing (gamepad 2 A held; any driver stick input or a shot takes control back).
 */
internal class DriverControlCommand(
    private val drive: DriveSubsystem,
    private val localizer: SnapshotLocalizer,
    private val shootingHold: ShootingDriveHold,
    private val hiveHeadingLock: PedroHiveHeadingLock,
    private val vision: TeleOpVision,
    private val profiler: LoopProfiler,
    private val autoDog: TeleOpAutoDog?,
    private val automaticMode: Boolean,
    private val pollen: PollenSensors
) : Command() {
    private var controls = ControlSnapshot()
    private var aimPressed = false
    private var poseValid = false
    private var shooting = false
    private var previousSavePressed = false
    private var previousAimPressed = false
    private var savedHiveLocation: Pose? = null
    private var manualHiveTakeover = false

    val hiveAutoAim = HiveAutoAim()
    var hiveAimRequest = HiveAimRequest()
        private set
    var savedHiveHeading: Double? = null
        private set
    var rotatingToSavedHive = false
        private set
    var headingError: Double? = null
        private set
    val holdingPosition: Boolean get() = shootingHold.active
    /** True while Auto Dog drives the robot this loop. */
    var chasing = false
        private set
    /** True while Auto Dog drives onto a ball, so the intake should run. */
    var chasingTarget = false
        private set
    val directDrive: Boolean get() = automaticMode && !chasing

    init {
        named("Driver control")
        requires(drive)
    }

    fun sampleControls(g1: ControlSnapshot, g2: ControlSnapshot) {
        controls = g1
        aimPressed = g2.y
        shooting = if (automaticMode) g1.right_bumper else (g1.right_bumper || g1.y) && !g1.left_bumper
        chasing = autoDog != null && g2.a && !shooting &&
            abs(g1.left_stick_y) <= MANUAL_DRIVE_DEADBAND && abs(g1.left_stick_x) <= MANUAL_DRIVE_DEADBAND &&
            abs(g1.right_stick_x) <= MANUAL_TURN_DEADBAND
        chasingTarget = false
        poseValid = false
        if (!chasing) autoDog?.released()
    }

    fun samplePose(pose: Pose, odometryReady: Boolean) {
        poseValid = odometryReady && pose.x().isFinite() && pose.y().isFinite() && pose.heading().isFinite()
        autoDog?.update(pose.takeIf { poseValid })
    }

    val chaseStatus: String
        get() = when {
            !chasing -> "ready"
            !poseValid -> "STOPPED (Pinpoint unavailable)"
            pollen.full -> "STOPPED (storage full)"
            !chasingTarget -> "STOPPED"
            else -> "CHASING"
        }

    fun commitDirectDrive() = profiler.measure(LoopStage.DRIVE_TOTAL) {
        drive.drive(-controls.left_stick_y.toDouble(), controls.left_stick_x.toDouble(), controls.right_stick_x.toDouble())
        profiler.measure(LoopStage.DRIVE_OUTPUT) { drive.commitOutputs() }
    }

    override val isDone: Boolean get() = false

    override fun start() {
        // NextFTC calls start after sampleControls on the first frame.
        manualHiveTakeover = false
        hiveAutoAim.cancel()
    }

    override fun update() {
        if (directDrive) return
        profiler.measure(LoopStage.DRIVE_TOTAL) {
            if (!automaticMode) updateChassisInputs()
            if (chasing) {
                rotatingToSavedHive = false
                if (shootingHold.active) shootingHold.stop()
                val power = if (poseValid && !pollen.full) autoDog?.chasePower() else null
                chasingTarget = power != null && autoDog?.aim != null && !autoDog.gaveUp
                drive.driveChase(power ?: DrivePower.STOP)
                headingError = null
            } else {
                updateChassisAim()
            }
        }
    }

    // Keep button edges and shot release state current even while Auto Dog owns the wheels.
    private fun updateChassisInputs() {
        val manualTurn = controls.right_stick_x.toDouble()
        val wasTracking = hiveAutoAim.enabled
        hiveAutoAim.buttons(controls.dpad_right, controls.dpad_left, manualTurn)
        if (wasTracking && abs(manualTurn) > MANUAL_TURN_DEADBAND) manualHiveTakeover = true
        if (hiveAutoAim.enabled) {
            manualHiveTakeover = false
            rotatingToSavedHive = false
        }
        if (!shooting) manualHiveTakeover = false
        updateSavedAim(localizer.pose())
    }

    private fun updateChassisAim() {
        val pose = localizer.pose()
        val forward = -controls.left_stick_y.toDouble()
        val strafe = controls.left_stick_x.toDouble()
        val manualTurn = controls.right_stick_x.toDouble()
        val turningManually = abs(manualTurn) > MANUAL_TURN_DEADBAND

        if (!poseValid) {
            rotatingToSavedHive = false
            headingError = null
            if (shootingHold.active) shootingHold.stop()
            drive.drive(forward, strafe, manualTurn)
            return
        }

        var turn = manualTurn
        var error: Double? = null
        if (turningManually) {
            rotatingToSavedHive = false
        } else if (rotatingToSavedHive) {
            val target = checkNotNull(savedHiveHeading)
            error = wrapAngle(target - pose.heading())
            if (abs(error) <= HEADING_TOLERANCE_RADIANS) {
                rotatingToSavedHive = false
            } else {
                val correction = (-TURN_GAIN * error).coerceIn(-MAX_AUTO_TURN, MAX_AUTO_TURN)
                turn = if (abs(correction) < MIN_AUTO_TURN) sign(correction) * MIN_AUTO_TURN else correction
            }
        }

        hiveAimRequest = hiveAutoAim.request(vision.frame.packet, vision.poseForAim, pose.heading())
        val hiveHeading = hiveAimRequest.targetHeading
        if (hiveAutoAim.enabled && hiveHeading != null) {
            // Pedro turn is CCW while the drive mixer takes clockwise stick turn.
            turn = -hiveHeadingLock.calculate(forward, strafe, hiveHeading).turn()
            error = hiveAimRequest.error
        }

        val stationaryShooting = shooting && !hiveAutoAim.enabled && !manualHiveTakeover
        if (shooting && !shootingHold.active) rotatingToSavedHive = false
        val holding = (stationaryShooting || shootingHold.active) && profiler.measure(LoopStage.DRIVE_HOLD) {
            shootingHold.update(stationaryShooting, pose)
        }
        if (!holding) drive.drive(forward, strafe, turn)
        headingError = error
    }

    private fun updateSavedAim(pose: Pose) {
        if (poseValid && controls.x && !previousSavePressed) {
            savedHiveLocation = pose
            savedHiveHeading = null
            rotatingToSavedHive = false
        }
        previousSavePressed = controls.x
        // Gamepad 1 Y is reserved for hold-to-run manual shooting.
        if (poseValid && aimPressed && !previousAimPressed) {
            hiveAutoAim.cancel()
            savedHiveHeading = savedHiveLocation?.let { atan2(it.y() - pose.y(), it.x() - pose.x()) }
            rotatingToSavedHive = savedHiveHeading != null
        }
        previousAimPressed = aimPressed
    }

    override fun stop(interrupted: Boolean) {
        chasing = false
        hiveAutoAim.cancel()
        releaseHold()
        drive.stop()
    }

    fun releaseHold() = shootingHold.stop()

    private fun wrapAngle(angle: Double): Double {
        var wrapped = angle
        while (wrapped > Math.PI) wrapped -= 2.0 * Math.PI
        while (wrapped < -Math.PI) wrapped += 2.0 * Math.PI
        return wrapped
    }

    private companion object {
        const val MANUAL_TURN_DEADBAND = 0.05
        const val MANUAL_DRIVE_DEADBAND = 0.05
        const val HEADING_TOLERANCE_RADIANS = 0.035
        const val TURN_GAIN = 0.8
        const val MIN_AUTO_TURN = 0.12
        const val MAX_AUTO_TURN = 0.35
    }
}
