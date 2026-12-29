package org.firstinspires.ftc.teamcode.bench

import org.firstinspires.ftc.teamcode.autodog.AutoDogPipeline
import org.firstinspires.ftc.teamcode.autodog.CameraIntrinsics
import org.firstinspires.ftc.teamcode.autodog.CameraMount
import org.firstinspires.ftc.teamcode.autodog.ChaseController
import org.firstinspires.ftc.teamcode.autodog.ChaseMode
import org.firstinspires.ftc.teamcode.autodog.FlowerZones
import org.firstinspires.ftc.teamcode.autodog.FrameBalls
import org.firstinspires.ftc.teamcode.autodog.HiveFrame
import org.firstinspires.ftc.teamcode.autodog.PixelDetection
import org.firstinspires.ftc.teamcode.autodog.TargetingConfig
import org.firstinspires.ftc.teamcode.autodog.TrackerConfig

/** One operation is one synthetic 30 Hz camera frame through the production pipeline and drive law. */
internal fun dogBench(count: Int): Double {
    var frame: FrameBalls? = null
    val cfg = TrackerConfig.biobuzz()
    val pipeline = AutoDogPipeline(
        CameraIntrinsics.GLOBAL_SHUTTER_720P, CameraMount(z = 0.28, pitchRad = Math.toRadians(28.0)),
        cfg, TargetingConfig(
            keepOut = FlowerZones.of(cfg.fieldWidth, 0.25),
            bars = HiveFrame.bars(cfg.fieldWidth, 0.0254), barClearance = 0.26, maxChaseSpeed = 2.5,
        ),
        ChaseMode.GROUP, frames = { frame }, viewRangeM = { 2.5 }, maxTargetAgeS = { 0.25 },
    )
    val controller = ChaseController()
    var sum = 0.0
    repeat(count) { i ->
        val now = i / 30.0
        val rx = 0.38 + i * 0.002
        val ry = 0.79
        val theta = i * 0.0005
        val drift = (i % 11 - 5) * 0.35
        val detections = ArrayList<PixelDetection>(5)
        detections.add(PixelDetection(610.0 + drift, 336.0 + 0.3 * i, 'Y', 14.0))
        detections.add(PixelDetection(688.0 - drift, 343.0 + 0.3 * i, 'Y', 15.0))
        // Long enough to lose and then relink this track. The last detection always misses the floor.
        if (i % 64 < 44) detections.add(PixelDetection(876.0 + drift, 389.0, 'R', 29.0))
        detections.add(PixelDetection(403.0 + drift, 354.0, 'B', 22.0))
        detections.add(PixelDetection(680.0, 22.0, 'Y', 8.0))
        frame = FrameBalls(i + 1L, now - 0.012, true, 0.012, 6.0, detections, emptyList())
        pipeline.stepMode(i % 32 == 16, right = true)
        val aim = pipeline.update(now, rx, ry, theta)
        val tick = checkNotNull(pipeline.lastTick)
        sum += tick.matches + 3.0 * tick.spawned + 5.0 * tick.deleted + tick.rejected.sum()
        sum += pipeline.balls.size + (tick.target?.distance ?: 0.0)
        if (aim != null) {
            val power = controller.compute(rx, ry, theta, aim.x, aim.y)
            sum += aim.ballId + aim.count + aim.distance + power.forward + 2.0 * power.left + 3.0 * power.turn
        }
    }
    return sum
}
