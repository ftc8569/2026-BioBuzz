package org.firstinspires.ftc.teamcode.sim

import org.firstinspires.ftc.teamcode.autos.BlueFlowerTipAuto
import org.firstinspires.ftc.teamcode.autos.BlueGardenTipAuto
import org.firstinspires.ftc.teamcode.autos.HiveTracker
import org.firstinspires.ftc.teamcode.autos.RedFlowerTipAuto
import org.firstinspires.ftc.teamcode.autos.RedGardenTipAuto
import org.firstinspires.ftc.teamcode.autos.TipAuto
import org.firstinspires.ftc.teamcode.autos.TipAutoTuning
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.BeforeClass
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

/**
 * The backup tip autos in the simulator. It assumes that [TipAutoTuning.shooterRpm] scores from the start,
 * that balls leave to the front with the turret centered, and that a FLOWER gives a ball every
 * [FLOWER_SECONDS] while the bar is down and the intake runs at it. None of that is measured.
 */
class TipAutoSimTest {
    companion object {
        @BeforeClass @JvmStatic fun loadOpenCv() = nu.pattern.OpenCV.loadLocally()
        const val FLOWER_SECONDS = 0.3
    }

    private class Flowers(private val perFlower: Int = 4) {
        private val left = SimField.flowers.associateWith { perFlower }.toMutableMap()
        private var nextAt = 0.0
        private var id = 100
        fun update(run: SimAuto) {
            val w = run.world
            val down = abs((w.flowerServos["flowerLeft"] ?: 0.8) - 0.508) < 1e-6 && abs((w.flowerServos["flowerRight"] ?: 0.2) - 0.492) < 1e-6
            if (!down) nextAt = w.t + FLOWER_SECONDS
            if (!down || w.t < nextAt || w.work("intake1") < 0.5) return
            val p = w.pose
            val mx = p.x + (w.params.length / 2 + 1) * cos(p.h); val my = p.y + (w.params.length / 2 + 1) * sin(p.h)
            val flower = SimField.flowers.firstOrNull { mx > it.x0 - 1.5 && mx < it.x1 + 1.5 && my > it.y0 - 1.5 && my < it.y1 + 1.5 } ?: return
            if (left.getValue(flower) == 0 || w.hopper >= w.params.hopperCapacity) return
            left[flower] = left.getValue(flower) - 1
            w.balls += SimBall(id++, 'Y', mx, my)
            nextAt = w.t + FLOWER_SECONDS
        }
    }

    private fun garden(blue: Boolean) = listOf(1.5, 4.4, 7.3, 10.1).mapIndexed { i, x ->
        SimBall(i + 1, 'Y', if (blue) SimWorld.FIELD - x else x, if (blue) SimWorld.FIELD - 1.5 else 1.5) }

    /** The rebuilt flywheels as measured on December 30, 2026. */
    private fun rebuilt(p: SimParams) = p.copy(shooterStaticVolts = 3.55, shooterTau = 1.02 * p.shooterTau / SimParams().shooterTau,
        shooterRpmPerVolt = 400.0 * p.shooterRpmPerVolt / SimParams().shooterRpmPerVolt)

    private fun params(feedPerBall: Double) = rebuilt(SimParams()).let {
        // The blocker is nearly as slow as TeleOp allows for (700 ms), and the turret has to do the aiming.
        it.copy(feedSecondsPerBall = feedPerBall, servoSeconds = 0.65, turretTurns = true, shooterYawDeg = 0.0, shotSpeedPerRpm = it.shotSpeedPerRpm *
            ShooterSubsystem.DEFAULT_SHOOTER_PRESET * ShooterSubsystem.MAX_MOTOR_RPM / TipAutoTuning.shooterRpm)
    }

    /** Inches between the robot and the HIVE's supports at the closest, by run. */
    private var closest = 99.0
    private var worstAim = 0.0

    private fun watch(run: SimAuto) {
        val w = run.world
        for (bar in SimField.frame) closest = minOf(closest, -w.overlap(bar))
        // From the first second on, the turret has to stay on the HIVE, also on the drives.
        val blue = run.type.simpleName.startsWith("Blue")
        val lip = HiveTracker.lip(blue, w.pose.y < SimWorld.FIELD / 2)
        val bearing = Math.toDegrees(wrapRadians(kotlin.math.atan2(lip.y() - w.pose.y, lip.x() - w.pose.x) - w.pose.h))
        if (w.t > 1.0 && abs(bearing) < 85 && abs(w.pose.y - SimWorld.FIELD / 2) > 30 && w.stopped) worstAim = maxOf(worstAim, abs(bearing - w.turretDegrees))
    }

    private fun run(type: Class<out TipAuto>, feedPerBall: Double, perFlower: Int = 4, spilled: Boolean = false): SimAuto {
        closest = 99.0; worstAim = 0.0
        val blue = type.simpleName.startsWith("Blue")
        val flowers = Flowers(perFlower)
        val floor = garden(blue) + if (spilled) listOf(SimBall(9, 'Y', if (blue) SimWorld.FIELD - 38.0 else 38.0, if (blue) SimWorld.FIELD - 1.5 else 1.5)) else emptyList()
        val run = SimAuto(type, params(feedPerBall), floor, eachLoop = { flowers.update(it); watch(it) })
            .run(type.simpleName, "backup tip auto", if (blue) "blue" else "red")
        val w = run.world
        println("${type.simpleName} feed=$feedPerBall flower=$perFlower: ended ${run.finishedAt}, error ${run.error}, shots ${w.shots}, in ${w.shotsIn}, " +
            "tips ${w.tips}, frame gap ${"%.1f".format(closest)}, aim off ${"%.1f".format(worstAim)}, pickups ${w.pickups}, wall ${"%.0f".format(w.hardestWallHit)}, obstacles ${w.obstacleContacts} at ${"%.0f".format(w.hardestObstacleHit)}, end ${w.pose}")
        if (System.getenv("TIP_LOG") != null) w.events.forEach { println("   %.2f %s %s".format(it.t, it.type, it.text)) }
        return run
    }

    private fun assertSafe(run: SimAuto) {
        val w = run.world
        val name = "end ${w.pose}"
        assertEquals(name, null, run.error)
        assertTrue("$name finished at ${run.finishedAt}", (run.finishedAt ?: 99.0) < 29.8)
        assertTrue("motors off", run.motorsOff)
        assertTrue("wall at ${w.hardestWallHit}", w.hardestWallHit < 18.0)
        assertTrue("obstacle at ${w.hardestObstacleHit}", w.hardestObstacleHit < 15.0)
        assertTrue("hit the HIVE frame", w.events.none { it.text.contains("HIVE frame") })
        assertTrue("supports at $closest in", closest > 4.0)
        assertTrue("turret off by $worstAim", worstAim < 6.0)
        assertEquals("hood", 0.60, w.hoodCommand!!, 1e-9)
        assertTrue("off the wall", w.left)
        assertEquals("descorer up again", 0.80, w.flowerServos["flowerLeft"] ?: 0.80, 1e-6)
    }

    @Test fun `two flowers tips twice and parks, on both sides`() {
        for (type in listOf(RedFlowerTipAuto::class.java, BlueFlowerTipAuto::class.java)) for (feed in listOf(0.35, 0.8)) {
            val run = run(type, feed)
            assertSafe(run)
            assertTrue("tips ${run.world.tips}", run.world.tips >= 2)
            assertTrue("parked", run.world.parked(if (type == RedFlowerTipAuto::class.java) SimAlliance.RED else SimAlliance.BLUE))
        }
    }

    @Test fun `two flowers still tips twice with a slow feed`() {
        for (type in listOf(RedFlowerTipAuto::class.java, BlueFlowerTipAuto::class.java)) {
            val run = run(type, 1.2)
            assertSafe(run)
            assertEquals(2, run.world.tips)
        }
    }

    /** One garden ball stays in the corner here, and this simulator takes spilled balls off the field: the spare load is needed. */
    @Test fun `the garden route fetches the spare load for the second tip when the feed is quick`() {
        for (type in listOf(RedGardenTipAuto::class.java, BlueGardenTipAuto::class.java)) {
            val run = run(type, 0.35)
            assertSafe(run)
            assertTrue("tips ${run.world.tips}", run.world.tips >= 2)
            assertTrue("parked", run.world.parked(if (type == RedGardenTipAuto::class.java) SimAlliance.RED else SimAlliance.BLUE))
        }
    }

    /** A fourth ball from the garden or the spill is enough. */
    @Test fun `the garden route tips twice without the spare load when it gets four balls`() {
        for (type in listOf(RedGardenTipAuto::class.java, BlueGardenTipAuto::class.java)) for (feed in listOf(0.8, 1.2)) {
            val run = run(type, feed, spilled = true)
            assertSafe(run)
            assertTrue("tips ${run.world.tips}", run.world.tips >= 2)
        }
    }

    @Test fun `empty flowers end in the parking spot, not in an error`() {
        for (type in listOf(RedGardenTipAuto::class.java, RedFlowerTipAuto::class.java)) {
            val run = run(type, 0.8, perFlower = 0)
            assertSafe(run)
            assertEquals(1, run.world.tips)
            assertTrue(run.world.parked(SimAlliance.RED))
        }
    }

    /** Off-nominal robots, as tools/sim/stress.sh draws them. TIP_STRESS=n prints the rates; no pass mark but no errors. */
    @Test fun `random robots never end in an error or run past the end`() {
        val runs = System.getenv("TIP_STRESS")?.toIntOrNull() ?: 6
        for (type in listOf(RedGardenTipAuto::class.java, RedFlowerTipAuto::class.java)) {
            var one = 0; var two = 0; var parked = 0; var frame = 0
            for (i in 0 until runs) {
                val seed = StressTable.seed(1228, i)
                val build = StressTable.build(StressTable.values(StressTable.draw(seed)), seed)
                val scale = ShooterSubsystem.DEFAULT_SHOOTER_PRESET * ShooterSubsystem.MAX_MOTOR_RPM / TipAutoTuning.shooterRpm
                val flowers = Flowers()
                val run = SimAuto(type, rebuilt(build.params).copy(shotSpeedPerRpm = build.params.shotSpeedPerRpm * scale, turretTurns = true,
                    shooterYawDeg = build.params.shooterYawDeg - 180.0), garden(false),
                    placement = build.placement, eachLoop = flowers::update, reuseStart = true).run("stress", "", "red")
                assertEquals("run $i", null, run.error)
                assertTrue("run $i ended ${run.finishedAt}", (run.finishedAt ?: 99.0) < 30.0)
                if (run.world.tips >= 1) one++
                if (run.world.tips >= 2) two++
                if (run.world.parked(SimAlliance.RED)) parked++
                if (run.world.events.any { it.text.contains("Touched the HIVE frame") }) frame++
            }
            println("STRESS ${type.simpleName} n=$runs tip1=$one tip2=$two parked=$parked frame=$frame")
        }
    }
}
