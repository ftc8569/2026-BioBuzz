package org.firstinspires.ftc.teamcode.teleop.commands

import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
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
    private val autoDog: TeleOpAutoDog? = null
) : Command() {
    private var controls = ControlSnapshot()
    private var aimPressed = false
    private var chaseHeld = false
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
    val chasingTarget: Boolean get() = chasing && autoDog?.aim != null && !autoDog.gaveUp

    init {
        named("Driver control")
        requires(drive)
    }

    fun sampleControls(g1: ControlSnapshot, g2: ControlSnapshot) {
        controls = g1
        aimPressed = g2.y
        chaseHeld = g2.a
    }

    override val isDone: Boolean get() = false

    override fun start() {
        chasing = false
        manualHiveTakeover = false
        hiveAutoAim.cancel()
    }

    override fun update() = profiler.measure(LoopStage.DRIVE_TOTAL) {
        val pose = localizer.pose()
        val forward = -controls.left_stick_y.toDouble()
        val strafe = controls.left_stick_x.toDouble()
        val manualTurn = controls.right_stick_x.toDouble()
        val turningManually = abs(manualTurn) > MANUAL_TURN_DEADBAND

        val wasTracking = hiveAutoAim.enabled
        hiveAutoAim.buttons(controls.dpad_right, controls.dpad_left, manualTurn)
        if (wasTracking && turningManually) manualHiveTakeover = true
        if (hiveAutoAim.enabled) {
            manualHiveTakeover = false
            rotatingToSavedHive = false
        }
        updateSavedAim(pose)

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

        val shooting = (controls.right_bumper || controls.y) && !controls.left_bumper
        if (!shooting) manualHiveTakeover = false
        val driverInput = abs(forward) > MANUAL_DRIVE_DEADBAND || abs(strafe) > MANUAL_DRIVE_DEADBAND || turningManually
        chasing = autoDog != null && chaseHeld && !shooting && !driverInput
        if (chasing) {
            // Auto Dog drives; with no target the robot stops, so releasing G2 A is the dead-man switch.
            rotatingToSavedHive = false
            if (shootingHold.active) shootingHold.stop()
            drive.driveChase(checkNotNull(autoDog).chasePower() ?: DrivePower.STOP)
            headingError = null
            return@measure
        }
        autoDog?.released()
        val stationaryShooting = shooting && !hiveAutoAim.enabled && !manualHiveTakeover
        if (shooting && !shootingHold.active) rotatingToSavedHive = false
        val holding = (stationaryShooting || shootingHold.active) && profiler.measure(LoopStage.DRIVE_HOLD) {
            shootingHold.update(stationaryShooting, pose)
        }
        if (!holding) drive.drive(forward, strafe, turn)
        headingError = error
    }

    private fun updateSavedAim(pose: Pose) {
        if (controls.x && !previousSavePressed) {
            savedHiveLocation = pose
            savedHiveHeading = null
            rotatingToSavedHive = false
        }
        previousSavePressed = controls.x
        // Gamepad 1 Y is reserved for hold-to-run manual shooting.
        if (aimPressed && !previousAimPressed) {
            hiveAutoAim.cancel()
            savedHiveHeading = savedHiveLocation?.let { atan2(it.y() - pose.y(), it.x() - pose.x()) }
            rotatingToSavedHive = savedHiveHeading != null
        }
        previousAimPressed = aimPressed
    }

    override fun stop(interrupted: Boolean) {
        chasing = false
        hiveAutoAim.cancel()
        shootingHold.stop()
        drive.stop()
    }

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
