package org.firstinspires.ftc.teamcode.teleop.controls

import org.firstinspires.ftc.teamcode.wrapAngle
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.Vec3
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

internal data class LauncherGeometry(val forwardMeters: Double, val leftMeters: Double, val yawRadians: Double)

internal data class MovingShot(
    val turretDegrees: Double,
    val flightSeconds: Double?,
    val launchRelativeDistanceMeters: Double
)

/** Planar intercept using a stationary target and constant chassis velocity over one shot. */
internal fun solveMovingShot(
    target: Vec3,
    pose: RobotPose,
    fieldVx: Double,
    fieldVy: Double,
    yawRate: Double,
    launcher: LauncherGeometry,
    releaseSeconds: Double,
    horizontalSpeed: Double?
): MovingShot? {
    if (!releaseSeconds.isFinite() || releaseSeconds < 0.0) return null
    val releaseYaw = pose.headingRadians + yawRate * releaseSeconds
    val launcherYaw = releaseYaw + launcher.yawRadians
    val c = cos(releaseYaw)
    val s = sin(releaseYaw)
    val pivotX = c * launcher.forwardMeters - s * launcher.leftMeters
    val pivotY = s * launcher.forwardMeters + c * launcher.leftMeters
    val dx = target.x - (pose.xMeters + fieldVx * releaseSeconds + pivotX)
    val dy = target.y - (pose.yMeters + fieldVy * releaseSeconds + pivotY)
    val distance = sqrt(dx * dx + dy * dy)
    if (!launcherYaw.isFinite() || !distance.isFinite() || distance < 0.15) return null

    // An offset pivot also has tangential velocity as the chassis rotates.
    val vx = fieldVx - yawRate * pivotY
    val vy = fieldVy + yawRate * pivotX
    val flight = if (horizontalSpeed != null) {
        if (!horizontalSpeed.isFinite() || horizontalSpeed <= 0.0) return null
        val radial = (dx * vx + dy * vy) / distance
        val lateral = (dx * vy - dy * vx) / distance
        // A straight trajectory cancels the inherited lateral velocity and closes the remaining range.
        val forwardSquared = horizontalSpeed * horizontalSpeed - lateral * lateral
        if (forwardSquared < 0.0) return null
        val closingSpeed = sqrt(forwardSquared) + radial
        if (!closingSpeed.isFinite() || closingSpeed <= 0.0) return null
        distance / closingSpeed
    } else 0.0

    val leadX = dx - vx * flight
    val leadY = dy - vy * flight
    val launchDistance = if (horizontalSpeed == null) distance else sqrt(leadX * leadX + leadY * leadY)
    if (!launchDistance.isFinite() || launchDistance < 0.15) return null
    val relative = atan2(leadY, leadX) - launcherYaw
    return MovingShot(Math.toDegrees(wrapAngle(relative)), if (horizontalSpeed == null) null else flight, launchDistance)
}
