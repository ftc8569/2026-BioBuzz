package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning
import org.firstinspires.ftc.teamcode.teleop.controls.TURRET_TRAVEL
import org.firstinspires.ftc.teamcode.teleop.controls.TurretControl
import org.firstinspires.ftc.teamcode.teleop.controls.readTurretCalibration
import org.firstinspires.ftc.teamcode.teleop.vision.HiveColor
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.vision.HiveCameraMount
import org.firstinspires.ftc.teamcode.vision.METERS_PER_INCH
import org.firstinspires.ftc.teamcode.wrapAngle
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Keeps the turret on the alliance's raised CELL for a whole auto, as TeleOp does after START. An auto knows
 * where it stands, so the aim comes from the pose and needs neither the camera nor a measured angle.
 * The camera's confirmed lip ([TeleOpVision.redBearing]) corrects it by up to
 * [TipAutoTuning.cameraCorrectionDegrees]. A larger difference is taken for a wrong fix and ignored.
 */
internal class HiveTracker(
    private val hardware: TurretHardware?,
    private val blue: Boolean,
    private val vision: TeleOpVision?,
    private val clockMillis: () -> Long,
    private val visionMillis: () -> Double
) {
    private val calibration = readTurretCalibration()
    private val control = TurretControl(calibration)
    private val leftSign = MatchTeleOpTuning.turretLeftSign
    private val rightSign = MatchTeleOpTuning.turretRightSign
    private var errorDegrees = Double.NaN

    /** The raised CELL: true for the one on the audience's side. A TIP raises the other. */
    var audienceSide = !blue
    var status = "waiting"
        private set
    /** The CCW angle last sent to the servos, 0 to the robot's front. */
    val commandedDegrees: Double? get() = control.lastPosition?.let { (it - 0.5) * TURRET_TRAVEL }

    /** Why the turret could not aim at all, or null. */
    val problem: String? get() = when {
        hardware == null -> "turretLeft or turretRight is not in the configuration"
        !calibration.valid -> "check turret limits and travel time in MatchTeleOpTuning"
        !TurretHardware.validSigns(leftSign, rightSign) -> "turret signs must be 1 or -1 in MatchTeleOpTuning"
        else -> null
    }

    /** From the turret's axis to the middle of the raised CELL's lower lip, in degrees CCW from the robot's front. */
    fun poseBearing(pose: Pose): Double {
        val pivot = HiveCameraMount.PIVOT_FORWARD_METERS / METERS_PER_INCH
        val lip = lip(blue, audienceSide)
        val h = pose.heading()
        return Math.toDegrees(wrapAngle(atan2(lip.y() - pose.y() - pivot * sin(h), lip.x() - pose.x() - pivot * cos(h)) - h))
    }

    /** Once per loop, after the pose was read. */
    fun update(pose: Pose) {
        vision?.update(Pose(pose.x() - CENTER, pose.y() - CENTER, pose.heading()), visionMillis(), false)
        if (problem != null || !pose.x().isFinite() || !pose.y().isFinite() || !pose.heading().isFinite()) {
            status = problem ?: "no pose"
            errorDegrees = Double.NaN
            return
        }
        val fromPose = poseBearing(pose)
        val seen = vision?.takeIf { it.trackedAudienceSide == audienceSide }?.redBearing?.let(Math::toDegrees)
        val difference = seen?.let { Math.toDegrees(wrapAngle(Math.toRadians(it - fromPose))) }
        val limit = TipAutoTuning.cameraCorrectionDegrees
        val correction = difference?.takeIf { abs(it) <= limit } ?: 0.0
        status = when {
            difference == null -> "by pose"
            abs(difference) > limit -> "by pose, camera is off by %.0f deg".format(difference)
            else -> "by pose and camera (%+.1f deg)".format(difference)
        }
        val wanted = Math.toDegrees(wrapAngle(Math.toRadians(fromPose + correction - MatchTeleOpTuning.launcherYawDegrees)))
        val reachable = wanted.coerceIn(calibration.minDegrees, calibration.maxDegrees)
        if (reachable != wanted) status = "HIVE outside the turret's travel"
        val position = control.target(reachable, TOLERANCE_DEGREES) ?: return
        if (position != control.lastPosition) {
            // As in AutomaticMatchControl: a larger servo command turns this turret clockwise.
            checkNotNull(hardware).write(1.0 - position, leftSign, rightSign)
            val delay = control.committed(position, clockMillis())
            vision?.setTurretYaw(Math.toRadians((position - 0.5) * TURRET_TRAVEL))
            vision?.pauseLocalization(delay)
        }
        errorDegrees = abs(wanted - checkNotNull(commandedDegrees))
    }

    /** Settled, by the estimated travel time, and pointing within [toleranceDegrees] of the CELL. */
    fun onTarget(toleranceDegrees: Double): Boolean =
        errorDegrees <= toleranceDegrees && control.ready(control.lastPosition, clockMillis())

    fun stop() {
        control.reset()
        errorDegrees = Double.NaN
        hardware?.stop()
    }

    companion object {
        private const val CENTER = 141.5 / 2
        /** Smaller corrections are not sent, so that a robot at rest does not keep restarting the travel time. */
        private const val TOLERANCE_DEGREES = 0.75

        /** Lower lip of a raised CELL in Pedro's frame, from the same field manual numbers as HiveAutoAim.upperLip. */
        fun lip(blue: Boolean, audienceSide: Boolean) = Pose(
            CENTER + if (blue) 12.75 else -12.75, CENTER + if (audienceSide) -19.27 else 19.27, 0.0)

        fun color(blue: Boolean) = if (blue) HiveColor.BLUE else HiveColor.RED
    }
}
