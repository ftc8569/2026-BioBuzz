package org.firstinspires.ftc.teamcode.bench

import org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim
import org.firstinspires.ftc.teamcode.teleop.vision.HiveColor
import org.firstinspires.ftc.teamcode.vision.HiveFieldModel
import org.firstinspires.ftc.teamcode.vision.HivePoseSolver
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.SnapScriptPacket
import org.firstinspires.ftc.teamcode.vision.TagObservation
import org.firstinspires.ftc.teamcode.vision.TimedVisionPose
import org.firstinspires.ftc.teamcode.vision.VisionOdometryFusion

/** Replay a 100 Hz control loop with 25 Hz camera captures and 43.5 ms of delay. */
internal fun hiveBench(count: Int): Double {
    val clock = SnapScriptBridge()
    val probe = clock.syncProbe(1000.0)
    check(clock.accept(doubleArrayOf(-1.0, probe[2], probe[3], 502.0, 503.0, 1.0, 502.0, 1.0), 1007.0))
    val fusion = VisionOdometryFusion()
    val aim = HiveAutoAim()
    val raw = DoubleArray(32)
    var packet: SnapScriptPacket? = null
    var timed: TimedVisionPose? = null
    var sum = 0.0
    repeat(count) { i ->
        val now = 1010.0 + 10.0 * i
        val odometry = RobotPose(-.45 + .004 * i, -1.25 + .001 * i, Math.toRadians(55.0 + .2 * i))
        if (i % 4 == 0 && i !in 140..171) {
            raw[0] = when {
                i % 64 == 0 -> 0.0 // No valid fit.
                i % 28 == 0 -> 5.0 // Blue only.
                else -> 7.0
            }
            raw[1] = -.45 + .004 * (i - 4.35) + if (i % 52 == 0) .8 else .02
            raw[2] = -1.25 + .001 * (i - 4.35) - .01
            raw[3] = .4
            raw[4] = 90.0 - (56.0 + .2 * (i - 4.35))
            raw[5] = (i / 2 % 60).toDouble()
            raw[6] = -(i / 2 % 60).toDouble()
            raw[7] = now - 507.0
            check(clock.accept(raw, now))
            packet = SnapScriptPacket.decode(raw, 0.0, 0.0, Math.PI / 2)
            val stamp = clock.captureTime(raw, 37.5, now, 2.0)
            timed = packet?.let { TimedVisionPose(it.robot, stamp[0], it.cameraEntryMillis, stamp[1], now) }
        }
        aim.buttons(i == 0 || i == 196, i == 48 || i == 176, if (i == 188) .2 else 0.0)
        val fused = fusion.update(now, odometry.takeUnless { i in 90..93 }, timed, .15, aim.enabled)
        val request = aim.request(packet, fusion.poseForAim, odometry.headingRadians)
        sum += fused.xMeters + 2 * fused.yMeters + 3 * fused.headingRadians +
            (request.targetHeading ?: 0.0) + (request.error ?: 0.0) + (request.target?.point?.z ?: 0.0) +
            (fusion.rejection?.length ?: 0) + request.status.length +
            (if (aim.color == HiveColor.RED) 1 else 0)
    }
    return sum
}

/** Exercise the alternate raw-tag localizer, including one geometrically inconsistent tag. */
internal fun solverBench(count: Int): Double {
    val solver = HivePoseSolver()
    val ids = intArrayOf(30, 31, 38, 40)
    var sum = 0.0
    repeat(count) { i ->
        val expected = RobotPose(-.26 + .012 * i, .51 - .003 * i, -.61 + .02 * i)
        val inverse = expected.asTransform().inverse()
        val observations = ids.map { id ->
            val angle = if (id < 38) .73 + .01 * i else -.92 + .005 * i
            val tag = checkNotNull(HiveFieldModel.tagPose(id, angle))
            val transform = if (i % 8 == 7 && id == 40) expected.asTransform() else inverse
            TagObservation(id, transform * tag)
        }
        val fit = checkNotNull(solver.solve(observations))
        sum += fit.robot.xMeters + 2 * fit.robot.yMeters + 3 * fit.robot.headingRadians +
            checkNotNull(fit.redHiveAngleRadians) + checkNotNull(fit.blueHiveAngleRadians) +
            fit.tagCount + fit.residualMeters
    }
    return sum
}
