package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.wrapAngle
import kotlin.math.cos
import kotlin.math.sin

data class SnapScriptPacket(
    val camera: Vec3, val robot: RobotPose,
    val redAngle: Double?, val blueAngle: Double?,
    val cameraEntryMillis: Double, val gyroUsed: Boolean
) {
    /** The zero-angle decode already removed both offsets along the turret heading.
     * Put the pivot offset back and remove it along the chassis heading instead. */
    internal fun atTurretYaw(radians: Double): SnapScriptPacket {
        if (radians == 0.0) return this
        val turret = robot.headingRadians
        val chassis = wrapAngle(turret - radians)
        val pivot = HiveCameraMount.PIVOT_FORWARD_METERS
        return copy(robot = RobotPose(
            robot.xMeters + pivot * (cos(turret) - cos(chassis)),
            robot.yMeters + pivot * (sin(turret) - sin(chassis)),
            chassis
        ))
    }

    companion object {
        /** Only the first eight values carry data, regardless of SDK padding and native isValid. */
        fun decode(
            values: DoubleArray, forwardMeters: Double, leftMeters: Double,
            opticalXAxisMountYaw: Double, nativeHeadingDirection: Double = -1.0,
            nativeHeadingOffsetRadians: Double = 0.0
        ): SnapScriptPacket? {
            if (values.size < 8 || !forwardMeters.isFinite() || !leftMeters.isFinite() ||
                !opticalXAxisMountYaw.isFinite() || !nativeHeadingOffsetRadians.isFinite() ||
                (nativeHeadingDirection != 1.0 && nativeHeadingDirection != -1.0)) return null
            for (i in 0..7) if (!values[i].isFinite()) return null
            val flags = values[0].toInt()
            if (flags.toDouble() != values[0] || flags !in 1..15 ||
                flags and 1 == 0 || flags and 6 == 0 || values[7] <= 0.0) return null

            // Field gyro solves are already CCW positive. Only native angles need calibration.
            val gyro = flags and 8 != 0
            val yaw = Math.toRadians(values[4]) - opticalXAxisMountYaw
            val heading = wrapAngle(if (gyro) yaw else yaw * nativeHeadingDirection + nativeHeadingOffsetRadians)
            val c = cos(heading)
            val s = sin(heading)
            val camera = Vec3(values[1], values[2], values[3])
            val robot = RobotPose(
                camera.x - c * forwardMeters + s * leftMeters,
                camera.y - s * forwardMeters - c * leftMeters,
                heading
            )
            return SnapScriptPacket(
                camera, robot,
                if (flags and 2 != 0) Math.toRadians(values[5]) else null,
                if (flags and 4 != 0) Math.toRadians(values[6]) else null,
                values[7], gyro
            )
        }
    }
}
