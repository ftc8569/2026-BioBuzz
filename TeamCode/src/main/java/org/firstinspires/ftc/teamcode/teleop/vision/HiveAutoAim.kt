package org.firstinspires.ftc.teamcode.teleop.vision

import com.bylazar.configurables.annotations.Configurable
import dev.frozenmilk.sinister.loading.Pinned
import org.firstinspires.ftc.teamcode.vision.*
import kotlin.math.*

@Configurable @Pinned
class HiveAimTuning {
    @Pinned companion object {
        @JvmField @Volatile var headingGain=1.5
        @JvmField @Volatile var maxTurnPower=.35
        @JvmField @Volatile var headingToleranceDegrees=2.0
        @JvmField @Volatile var shooterYawLeftDegrees=0.0
    }
}

internal enum class HiveColor { BLUE, RED }
internal data class HiveAimTarget(val point: Vec3, val audienceSide: Boolean)
internal data class HiveAimRequest(val targetHeading: Double?=null, val error: Double?=null,
                                   val target: HiveAimTarget?=null, val status: String="Off")

/** No hardware access. A fresh angle and capture-aligned field pose are required to turn. */
internal class HiveAutoAim {
    var enabled=false; private set
    var color=HiveColor.BLUE; private set
    private var previousToggle=false
    private var previousColor=false
    private var cachedColor: HiveColor?=null
    private var cachedAngle=Double.NaN
    private var cachedTarget: HiveAimTarget?=null

    fun buttons(toggle: Boolean, switchColor: Boolean, manualTurn: Double) {
        if (toggle && !previousToggle) enabled=!enabled
        if (switchColor && !previousColor) color=if(color==HiveColor.BLUE) HiveColor.RED else HiveColor.BLUE
        previousToggle=toggle; previousColor=switchColor
        if(abs(manualTurn)>.05) cancel()
    }
    fun cancel() { enabled=false }

    fun request(packet: SnapScriptPacket?, fieldPose: RobotPose?, odometryHeading: Double): HiveAimRequest {
        if(!enabled) return OFF
        if(packet==null || fieldPose==null) return WAITING_FOR_VISION
        val angle=if(color==HiveColor.BLUE) packet.blueAngle else packet.redAngle
        if(angle==null) return HiveAimRequest(status="${color.name} HIVE not visible")
        if(color!=cachedColor || angle!=cachedAngle) {
            cachedColor=color; cachedAngle=angle; cachedTarget=upperCell(color,angle)
        }
        val target=cachedTarget ?: return HiveAimRequest(status="HIVE between states; auto-turn paused")
        val shooterYaw = HiveAimTuning.shooterYawLeftDegrees
        if (!fieldPose.xMeters.isFinite() || !fieldPose.yMeters.isFinite() || !fieldPose.headingRadians.isFinite() ||
            !odometryHeading.isFinite() || !shooterYaw.isFinite()) return HiveAimRequest(status="Invalid aim configuration")
        val dx=target.point.x-fieldPose.xMeters; val dy=target.point.y-fieldPose.yMeters
        if(hypot(dx,dy)<.15) return HiveAimRequest(status="Too close to HIVE for heading lock")
        val bearing=atan2(dy,dx)-Math.toRadians(shooterYaw)
        val error=wrap(bearing-fieldPose.headingRadians)
        return HiveAimRequest(wrap(odometryHeading+error),error,target,
            "Tracking ${color.name} ${if(target.audienceSide) "audience" else "opposite"} upper CELL")
    }

    companion object {
        private val OFF = HiveAimRequest()
        private val WAITING_FOR_VISION = HiveAimRequest(status = "Waiting for fresh synchronized vision")

        private fun wrap(a: Double)=atan2(sin(a),cos(a))
        fun upperCell(color: HiveColor, angle: Double): HiveAimTarget? {
            if(!angle.isFinite()) return null
            val (audience, opposite) = HiveFieldModel.cellCenters(color == HiveColor.RED, angle)
            if(abs(audience.z-opposite.z)<.03) return null
            return if(audience.z>opposite.z) HiveAimTarget(audience,true) else HiveAimTarget(opposite,false)
        }
    }
}
