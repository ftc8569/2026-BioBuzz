package org.firstinspires.ftc.teamcode.sim

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.hypot

/** The physics of [SimWorld] on its own, with no OpMode: obstacles, grip, shots and tipping, and the loop's timing. */
class SimPhysicsTest {
    private fun rad(degrees: Double) = Math.toRadians(degrees)
    private fun world(x: Double, y: Double, degrees: Double, params: SimParams = SimParams(), balls: List<SimBall> = emptyList()) =
        SimWorld(params, SimPose(x, y, rad(degrees)), balls)

    /** Runs the clock in the OpMode's 15 ms passes; [each] sets the motors. */
    private fun SimWorld.run(seconds: Double, each: SimWorld.() -> Unit) {
        val end = t + seconds
        while (t < end - 1e-9) { each(); advance(0.015) }
    }

    private val SimWorld.touches get() = events.count { it.text.startsWith("Touched the HIVE frame") || it.text.startsWith("Touched the FLOWER") }

    // ---- The HIVE frame

    private fun hitFrame(x: Double, y: Double, degrees: Double, expectX: Double?, expectY: Double?) {
        val w = world(x, y, degrees)
        w.run(3.0) { drive(1.0, 0.0, 0.0) }
        expectX?.let { assertEquals("x", it, w.pose.x, 0.3) }
        expectY?.let { assertEquals("y", it, w.pose.y, 0.3) }
        assertTrue("hit speed ${w.hardestObstacleHit}", w.hardestObstacleHit > 20)
        assertEquals("contacts", 1, w.obstacleContacts)
        assertEquals("one event for one contact, however long the robot pushes", 1, w.touches)
        assertEquals("HIVE frame", true, w.events.any { it.text.startsWith("Touched the HIVE frame at") })
        assertTrue("stopped", abs(w.vx) < 1.0)
    }

    private val left = SimField.CENTER - SimField.FRAME_HALF_X
    private val right = SimField.CENTER + SimField.FRAME_HALF_X
    private val front = SimField.CENTER - SimField.FRAME_HALF_Y
    private val back = SimField.CENTER + SimField.FRAME_HALF_Y

    @Test fun `driving into the frame from the left stops at its outer face`() = hitFrame(15.0, 70.75, 0.0, left - 9, 70.75)
    @Test fun `driving into the frame from the right stops at its outer face`() = hitFrame(125.0, 70.75, 180.0, right + 9, 70.75)
    @Test fun `driving into the frame from the audience side stops at the end of its bar`() = hitFrame(47.0, 20.0, 90.0, 47.0, front - 9)
    @Test fun `driving into the frame from the far side stops at the end of its bar`() = hitFrame(47.0, 120.0, -90.0, 47.0, back + 9)

    @Test fun `a robot pushing along the frame slides along it`() {
        val w = world(15.0, 57.0, 0.0)
        w.run(1.0) { drive(1.0, 0.5, 0.0) }
        assertTrue("x ${w.pose.x}", w.pose.x < left - 8.9)
        assertTrue("slid ${w.pose.y - 57}", w.pose.y > 57 + 10)
    }

    @Test fun `a robot passes between the side frames without touching them`() {
        for (width in listOf(18.0, 29.0)) {
            val w = world(SimField.CENTER, 15.0, 90.0, SimParams(width = width))
            w.run(3.0) { if (pose.y < 118) drive(1.0, 0.0, 0.0) else drive(0.0, 0.0, 0.0) }
            assertTrue("through, y ${w.pose.y}", w.pose.y > 110)
            assertEquals("contacts at width $width", 0, w.obstacleContacts)
            assertEquals(0.0, w.hardestObstacleHit, 0.0)
        }
    }

    // ---- The FLOWERS

    @Test fun `driving along the wall into a FLOWER stops at it`() {
        val flower = SimField.flowers.first { it.x0 == 0.0 }
        val w = world(9.0, 20.0, 90.0)
        w.run(3.0) { drive(1.0, 0.0, 0.0) }
        assertEquals(flower.y0 - 9, w.pose.y, 0.3)
        assertEquals(1, w.obstacleContacts)
        assertTrue(w.events.any { it.text.startsWith("Touched the FLOWER at") })
        assertEquals(0.0, w.hardestWallHit, 0.0)
        assertTrue(w.hardestObstacleHit > 20)
    }

    @Test fun `a robot 5 in off the wall drives past the FLOWER`() {
        val w = world(14.0, 20.0, 90.0)
        w.run(1.6) { drive(1.0, 0.0, 0.0) }
        assertTrue("y ${w.pose.y}", w.pose.y > 60)
        assertEquals(0, w.obstacleContacts)
    }

    @Test fun `every FLOWER is where the CAD says, against its wall`() {
        assertEquals(4, SimField.flowers.size)
        assertEquals(1, SimField.flowers.count { it.x0 == 0.0 && abs(it.cy - (SimField.CENTER - 23.39)) < 0.1 })
        assertEquals(1, SimField.flowers.count { it.x1 == SimField.SIZE && abs(it.cy - (SimField.CENTER + 23.39)) < 0.1 })
        assertEquals(1, SimField.flowers.count { it.y0 == 0.0 && abs(it.cx - (SimField.CENTER + 23.39)) < 0.1 })
        assertEquals(1, SimField.flowers.count { it.y1 == SimField.SIZE && abs(it.cx - (SimField.CENTER - 23.39)) < 0.1 })
    }

    // ---- Spinning and starting inside

    @Test fun `a robot spinning beside a FLOWER is pushed off it and never inside it`() {
        val w = world(14.0, 37.0, 0.0)
        var worst = 0.0
        w.run(3.0) { drive(0.0, 0.0, 1.0); SimField.obstacles.forEach { worst = maxOf(worst, overlap(it)) } }
        assertTrue("inside by $worst", worst < 0.05)
        assertTrue("moved ${hypot(w.pose.x - 14, w.pose.y - 37)}", hypot(w.pose.x - 14, w.pose.y - 37) < 8)
        assertTrue(w.obstacleContacts >= 1)
        assertTrue(w.pose.x.isFinite() && w.pose.y.isFinite())
    }

    @Test fun `a robot spinning in a corner stays inside the field`() {
        val w = world(9.5, 9.5, 0.0)
        var worst = 0.0
        w.run(3.0) { drive(0.0, 0.0, 1.0); worst = minOf(worst, wallGap) }
        assertTrue("through the wall by $worst", worst > -0.05)
        assertTrue(hypot(w.pose.x - 9.5, w.pose.y - 9.5) < 8)
    }

    @Test fun `a robot that starts overlapping the frame does not jump and is free once clear`() {
        val w = world(left - 5.0, 70.75, 0.0)
        assertTrue(w.events.any { it.text.contains("inside the HIVE frame") })
        var jump = 0.0
        var before = w.pose
        w.run(1.0) { drive(-1.0, 0.0, 0.0); jump = maxOf(jump, hypot(pose.x - before.x, pose.y - before.y)); before = pose }
        assertTrue("jump $jump", jump < 2.5)
        assertEquals("backing out does not count as a hit", 0, w.obstacleContacts)
        w.run(2.0) { drive(1.0, 0.0, 0.0) }
        assertEquals("it counts once it has been clear", 1, w.obstacleContacts)
    }

    @Test fun `a pushed ball never ends inside the frame`() {
        val ball = SimBall(1, 'Y', left - 3.0, 70.75)
        val w = world(left - 15.0, 70.75, 0.0, SimParams(preload = 4), listOf(ball))
        var worst = 0.0
        w.run(2.0) {
            drive(1.0, 0.0, 0.0)
            val b = SimField.frame[0]
            val d = hypot(ball.x - ball.x.coerceIn(b.x0, b.x1), ball.y - ball.y.coerceIn(b.y0, b.y1))
            worst = maxOf(worst, ball.radius - d)
        }
        assertTrue("inside by $worst", worst < 0.01)
    }

    // ---- Shots

    private val preset = org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.DEFAULT_SHOOTER_PRESET *
        org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.MAX_MOTOR_RPM

    private fun shoot(rpm: Double, from: SimPose = SimField.tunedFrom, params: SimParams = SimParams(), before: SimWorld.() -> Unit = {}): SimWorld {
        val w = SimWorld(params, from)
        w.before()
        w.launch(rpm)
        w.advance(2.0)
        return w
    }

    @Test fun `the preset from the tuned pose goes through the middle of red's mouth`() {
        val w = shoot(preset)
        val land = w.landings.single()
        assertEquals(SimShotResult.IN, land.result)
        assertEquals(SimAlliance.RED, land.hive)
        assertEquals(SimField.mouthCenterY(SimField.AUDIENCE), land.y, 0.2)
        assertEquals(1, w.shotsIn(SimAlliance.RED))
        assertEquals(0, w.shotsIn(SimAlliance.BLUE))
        assertTrue(w.events.any { it.type == "score" && it.text.contains("in the red HIVE") && it.text.contains("RPM") })
    }

    @Test fun `blue's turned-around pose goes through blue's mouth`() {
        val from = SimPose(SimField.SIZE - SimField.tunedFrom.x, SimField.SIZE - SimField.tunedFrom.y, SimField.tunedFrom.h + Math.PI)
        val land = shoot(preset, from).landings.single()
        assertEquals(SimShotResult.IN, land.result)
        assertEquals(SimAlliance.BLUE, land.hive)
    }

    @Test fun `a slower flywheel is short, a faster one long`() {
        val short = shoot(0.9 * preset).landings.single()
        assertEquals(SimShotResult.SHORT, short.result)
        assertTrue("came down at ${short.y}", short.y < SimField.lipY(SimField.AUDIENCE, true) + 3)
        assertEquals(SimShotResult.LONG, shoot(1.1 * preset).landings.single().result)
        assertTrue(shoot(0.9 * preset).events.any { it.type == "miss" && it.text.contains("short") && it.text.contains("RPM") })
    }

    @Test fun `a shot from the side of the mouth is wide`() {
        val from = SimPose(SimField.tunedFrom.x + 15, SimField.tunedFrom.y, SimField.tunedFrom.h)
        assertEquals(SimShotResult.WIDE, shoot(preset, from).landings.single().result)
    }

    @Test fun `a shot that hits a lip is short or long, and the window of shots that go in is a few percent wide`() {
        val p = SimParams()
        fun result(factor: Double): SimFlight {
            val speed = p.shotSpeedPerRpm * preset * factor
            val up = Math.toRadians(p.launchAngleDeg)
            val aim = SimField.tunedFrom.h + Math.toRadians(p.shooterYawDeg)
            return SimField.flight(SimField.tunedFrom.x, SimField.tunedFrom.y, p.launchHeight, speed * Math.cos(up) * Math.cos(aim),
                speed * Math.cos(up) * Math.sin(aim), speed * Math.sin(up), SimField.AUDIENCE, SimField.FAR)
        }
        val sweep = (0..80).map { 0.92 + it * 0.001 * 2 }.map { it to result(it) }
        val inside = sweep.filter { it.second.result == SimShotResult.IN }.map { it.first }
        assertTrue("in from ${inside.min()} to ${inside.max()}", inside.max() - inside.min() in 0.03..0.12)
        assertTrue(sweep.any { it.second.result == SimShotResult.SHORT && it.second.note.contains("low lip") })
        assertTrue(sweep.any { it.second.result == SimShotResult.LONG && it.second.note.contains("top lip") })
        assertTrue(sweep.none { it.second.result == SimShotResult.IN && it.first !in inside.min()..inside.max() })
    }

    @Test fun `a shot away from both HIVEs leaves the field`() {
        val w = shoot(preset, SimPose(SimField.tunedFrom.x, SimField.tunedFrom.y, SimField.tunedFrom.h + Math.PI))
        assertTrue(w.events.any { it.type == "miss" && it.text.contains("left the field") })
        assertEquals(0, w.shotsIn)
    }

    @Test fun `the robot's own speed adds to the ball's`() {
        // Shooting out of the rear toward -x from the right of the field, where no mouth is in the way.
        val from = SimPose(120.0, 30.0, 0.0)
        fun landing(power: Double) = shoot(preset, from) { run(0.6) { drive(power, 0.0, 0.0) } }.landings.single().x
        val standing = landing(0.0)
        assertTrue("backing up carries it farther", landing(-0.6) < standing - 10)
        assertTrue("driving forward cuts it short", landing(0.6) > standing + 10)
    }

    @Test fun `the calibration is by formula and follows the angle`() {
        val steep = SimParams(launchAngleDeg = 70.0)
        assertNotEquals(SimParams().shotSpeedPerRpm, steep.shotSpeedPerRpm, 1e-6)
        assertEquals(SimShotResult.IN, shoot(preset, params = steep).landings.single().result)
        assertTrue(SimParams().shotSpeedPerRpm * preset in 150.0..260.0)
    }

    // ---- Tipping

    @Test fun `a HIVE tips at 3 NECTAR and 3 POLLEN, not at 2, and at 8 POLLEN, not at 7`() {
        val p = SimParams()
        val withNectar = SimHive(SimAlliance.RED, p)
        assertFalse(withNectar.add()); assertFalse(withNectar.add())
        assertTrue("3 NECTAR + 3 POLLEN", withNectar.add())
        assertEquals(SimField.FAR, withNectar.side)
        assertEquals(0, withNectar.pollen)
        assertEquals(0, withNectar.nectar)
        repeat(7) { assertFalse("${it + 1} POLLEN", withNectar.add()) }
        assertTrue("8 POLLEN", withNectar.add())
        assertEquals(SimField.AUDIENCE, withNectar.side)
    }

    @Test fun `three shots in tip the HIVE, and the fourth meets the other side`() {
        val w = SimWorld(SimParams(), SimField.tunedFrom)
        repeat(3) { w.launch(preset); w.advance(0.05) }
        w.advance(1.0)
        assertEquals(3, w.shotsIn(SimAlliance.RED))
        assertEquals(1, w.tips(SimAlliance.RED))
        assertEquals(0, w.tips(SimAlliance.BLUE))
        assertEquals(1, w.tips)
        assertEquals(SimField.FAR, w.redHive.side)
        assertTrue(w.events.any { it.type == "tip" && it.text.contains("red HIVE tipped") })
        w.launch(preset); w.advance(2.0)
        assertEquals(3, w.shotsIn)
        assertNotEquals(SimShotResult.IN, w.landings.last().result)
    }

    // ---- Grip

    private fun speedAfter(seconds: Double, params: SimParams, forward: Double, turn: Double): SimWorld {
        val w = world(70.0, 70.0, 0.0, params)
        w.run(seconds) { drive(forward, 0.0, turn) }
        return w
    }

    @Test fun `push and turn share the grip`() {
        val grip = SimParams(gripAccel = 150.0)
        val straight = speedAfter(0.1, grip, 0.5, 0.0)
        val both = speedAfter(0.1, grip, 0.5, 0.5)
        assertTrue("limited by grip: ${straight.vx}", straight.vx <= 150 * 0.105)
        assertTrue("turning costs forward speed: ${both.vx} against ${straight.vx}", both.vx < 0.8 * straight.vx)
        val limit = hypot(both.vx / 0.105, both.omega * grip.turnRadius / 0.105)
        assertTrue("total $limit", limit <= 150 * 1.02)
    }

    @Test fun `a turn from rest is limited by the grip`() {
        val w = speedAfter(0.2, SimParams(gripAccel = 100.0), 0.0, 1.0)
        assertTrue("omega ${w.omega}", w.omega <= 100 / 14.0 * 0.21)
        assertTrue(w.omega > 0.3)
    }

    @Test fun `braking and reversing are limited by the grip`() {
        val grip = SimParams(gripAccel = 100.0, driveTau = 0.05)
        val w = world(30.0, 30.0, 0.0, grip)
        w.run(1.5) { drive(0.4, 0.0, 0.0) }
        val cruising = w.vx
        assertTrue(cruising > 25)
        w.run(0.15) { drive(0.0, 0.0, 0.0) }
        assertTrue("braked from $cruising to ${w.vx}", w.vx >= cruising - 100 * 0.15 * 1.02)
        val v0 = w.vx
        w.run(0.15) { drive(-0.4, 0.0, 0.0) }
        assertTrue("reversed from $v0 to ${w.vx}", w.vx >= v0 - 100 * 0.15 * 1.02)
    }

    @Test fun `slipping does not upset the dead wheels`() {
        val w = world(40.0, 40.0, 0.0, SimParams(gripAccel = 60.0))
        w.run(2.0) { drive(1.0, 0.3, 0.4) }
        val believed = w.believed
        assertEquals(w.pose.x, believed.x, 1e-6)
        assertEquals(w.pose.y, believed.y, 1e-6)
    }

    // ---- The loop's timing

    @Test fun `the same stalls come at the same times`() {
        fun times(seed: Long): List<Double> {
            val w = world(70.0, 70.0, 0.0, SimParams(loopStallSeconds = 0.15, loopStallEvery = 1.0, loopJitter = 0.3, seed = seed))
            val passes = ArrayList<Double>()
            while (w.t < 10.0) { val d = w.loopTime(); passes += d; w.advance(d) }
            return passes
        }
        assertEquals(times(7), times(7))
        assertNotEquals(times(7), times(8))
        val stalls = times(7).count { it == 0.15 }
        assertTrue("stalls $stalls", stalls in 9..10)
    }

    @Test fun `a slow loop takes 30 ms a pass`() {
        val w = world(70.0, 70.0, 0.0, SimParams(loopSeconds = 0.030))
        assertEquals(0.030, w.loopTime(), 1e-12)
    }

    // ---- The LOADING ZONES

    @Test fun `the LOADING ZONES are 23 by 11 in against their walls`() {
        val red = SimField.zone(SimAlliance.RED)
        val blue = SimField.zone(SimAlliance.BLUE)
        assertEquals(23.0, red.y1 - red.y0, 1e-9); assertEquals(11.0, red.x1 - red.x0, 1e-9)
        assertEquals(0.0, red.x0, 0.0); assertEquals(94.75, red.y0, 1e-9)
        assertEquals(SimField.SIZE - red.x1, blue.x0, 1e-9); assertEquals(SimField.SIZE - red.y1, blue.y0, 1e-9)
    }

    @Test fun `parked means partly in the zone and off the wall`() {
        assertTrue(world(15.0, 106.0, 0.0).parked(SimAlliance.RED))
        assertFalse(world(15.0, 106.0, 0.0).parked(SimAlliance.BLUE))
        assertFalse("outside", world(25.0, 106.0, 0.0).inLoadingZone(SimAlliance.RED))
        val onWall = world(9.0, 106.0, 0.0)
        assertTrue(onWall.inLoadingZone(SimAlliance.RED))
        assertFalse("still on the wall", onWall.left)
        assertFalse(onWall.parked(SimAlliance.RED))
        assertTrue(world(SimField.SIZE - 15.0, SimField.SIZE - 106.0, 180.0).parked(SimAlliance.BLUE))
    }
}
