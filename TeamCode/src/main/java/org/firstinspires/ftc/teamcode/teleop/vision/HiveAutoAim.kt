package org.firstinspires.ftc.teamcode.teleop.vision

import org.firstinspires.ftc.teamcode.wrapAngle
import com.bylazar.configurables.annotations.Configurable
import dev.frozenmilk.sinister.loading.Pinned
import org.firstinspires.ftc.teamcode.vision.*
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot

@Configurable @Pinned
class HiveAimTuning {
    @Pinned companion object {
        @JvmField @Volatile var headingGain = 1.5
        @JvmField @Volatile var maxTurnPower = .35
        @JvmField @Volatile var headingToleranceDegrees = 2.0
        @JvmField @Volatile var shooterYawLeftDegrees = 0.0
    }
}

internal enum class HiveColor {
    BLUE, RED;

    val missing = "$name HIVE not visible"
    val audience = "Tracking $name audience upper CELL"
    val opposite = "Tracking $name opposite upper CELL"
}

internal data class HiveAimTarget(val point: Vec3, val audienceSide: Boolean)
internal data class HiveAimRequest(
    val targetHeading: Double? = null, val error: Double? = null,
    val target: HiveAimTarget? = null, val status: String = "Off"
)

/** Require both a visible upper cell and the field pose projected from that capture. */
internal class HiveAutoAim {
    var enabled = false
        private set
    var color = HiveColor.BLUE
        private set
    private var previousToggle = false
    private var previousColor = false
    private var cachedColor: HiveColor? = null
    private var cachedAngle = Double.NaN
    private var cachedTarget: HiveAimTarget? = null

    fun buttons(toggle: Boolean, switchColor: Boolean, manualTurn: Double) {
        if (toggle && !previousToggle) enabled = !enabled
        if (switchColor && !previousColor) color = if (color == HiveColor.BLUE) HiveColor.RED else HiveColor.BLUE
        previousToggle = toggle
        previousColor = switchColor
        if (abs(manualTurn) > .05) cancel()
    }

    fun cancel() { enabled = false }

    fun request(packet: SnapScriptPacket?, fieldPose: RobotPose?, odometryHeading: Double): HiveAimRequest {
        if (!enabled) return OFF
        if (packet == null || fieldPose == null) return WAITING
        val angle = if (color == HiveColor.RED) packet.redAngle else packet.blueAngle
        if (angle == null) return HiveAimRequest(status = color.missing)
        if (angle != cachedAngle || color != cachedColor) {
            cachedTarget = upperCell(color, angle)
            cachedColor = color
            cachedAngle = angle
        }
        val target = cachedTarget ?: return TRANSITION
        val yaw = HiveAimTuning.shooterYawLeftDegrees
        if (!fieldPose.isFinite() || !odometryHeading.isFinite() || !yaw.isFinite()) return INVALID
        val dx = target.point.x - fieldPose.xMeters
        val dy = target.point.y - fieldPose.yMeters
        if (hypot(dx, dy) < .15) return TOO_CLOSE
        val error = wrapAngle(atan2(dy, dx) - Math.toRadians(yaw) - fieldPose.headingRadians)
        return HiveAimRequest(
            wrapAngle(odometryHeading + error), error, target,
            if (target.audienceSide) color.audience else color.opposite
        )
    }

    companion object {
        private val OFF = HiveAimRequest()
        private val WAITING = HiveAimRequest(status = "Waiting for fresh synchronized vision")
        private val TRANSITION = HiveAimRequest(status = "HIVE between states; auto-turn paused")
        private val INVALID = HiveAimRequest(status = "Invalid aim configuration")
        private val TOO_CLOSE = HiveAimRequest(status = "Too close to HIVE for heading lock")

        /** Midpoint of the raised opening's lower edge (field manual §9.6, figures 9-9 to 9-11).
         * Use the measured tip to select the raised stop so angle noise cannot shift the lip. */
        fun upperLip(color: HiveColor, angle: Double): HiveAimTarget? {
            val cell = upperCell(color, angle) ?: return null
            val x = if (color == HiveColor.RED) -12.75 else 12.75
            val y = if (cell.audienceSide) -19.27 else 19.27
            return cell.copy(point = Vec3(x, y, 53.5) * METERS_PER_INCH)
        }

        fun upperCell(color: HiveColor, angle: Double): HiveAimTarget? {
            if (!angle.isFinite()) return null
            val (front, back) = HiveFieldModel.cellCenters(color == HiveColor.RED, angle)
            if (abs(front.z - back.z) < .03) return null
            val audience = front.z > back.z
            return HiveAimTarget(if (audience) front else back, audience)
        }
    }
}
