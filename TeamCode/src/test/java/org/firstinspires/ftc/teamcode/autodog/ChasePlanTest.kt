package org.firstinspires.ftc.teamcode.autodog

import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/** The limits of a chase inside an autonomous routine. */
class ChasePlanTest {
    private val red = ChaseArea.ownHalf(blue = false)
    private val blue = ChaseArea.ownHalf(blue = true)
    private fun ball(id: Int, x: Double, y: Double) = MapBall(id, id, x, y, 0.0, 0.0, 'Y', 0.0)
    private fun limits(area: ChaseArea = red, budgetS: Double = 8.0, maxBalls: Int = 3) =
        ChaseLimits(area, budgetS = budgetS, maxBalls = maxBalls)

    // ---------------------------------------------------------------- frames
    @Test
    fun `a Pedro pose of an auto is the same spot in the tracker frame, in meters`() {
        val t = PedroFrame.toTracker(58.4934, 6.6, Math.toRadians(-90.0))
        assertEquals(58.4934 * 0.0254, t.x, 1e-12)
        assertEquals(6.6 * 0.0254, t.y, 1e-12)
        assertEquals(-Math.PI / 2, t.theta, 1e-12)
        val (px, py) = PedroFrame.toPedro(t.x, t.y)
        assertEquals(58.4934, px, 1e-9)
        assertEquals(6.6, py, 1e-9)
    }

    @Test
    fun `it lands where the TeleOp's odometry puts the same spot on the FIELD`() {
        // One spot, written both ways: from the FIELD's center as the auto dog TeleOps set the Pinpoint,
        // and from the FIELD's corner as the autos set it. Both must be one point for the tracker.
        val centerX = -13.5
        val centerY = 22.0
        val (tx, ty) = FieldFrame.inchesToTracker(centerX, centerY)
        val viaPedro = PedroFrame.toTracker(centerX + 72.0, centerY + 72.0, 0.4)
        assertEquals(tx, viaPedro.x, 1e-12)
        assertEquals(ty, viaPedro.y, 1e-12)
    }

    @Test
    fun `the pose that ChaseOdometry reads from an auto's localizer converts without a shift or a flip`() {
        val localizer = object : Localizer {
            var p = Pose(0.0, 0.0, 0.0)
            override fun setPose(pose: Pose) { p = pose }
            override fun state(): MotionState = MotionState.ofVelocity(p, Velocity(0.0, 0.0, 0.0))
            override fun update() {}
            override fun reset() {}
        }
        val odometry = ChaseOdometry(localizer)
        odometry.setStart(11.3267, 94.1791, Math.toRadians(90.0)) // the close parking spot of the red auto
        val read = checkNotNull(odometry.read())
        val t = PedroFrame.toTracker(read.x(), read.y(), read.heading())
        assertEquals(0.2877, t.x, 1e-4)
        assertEquals(2.3921, t.y, 1e-4)
        assertEquals(Math.PI / 2, t.theta, 1e-12)
        assertTrue("the red parking spot is on red's half", red.contains(t.x, t.y))
    }

    // ------------------------------------------------------------------ area
    @Test
    fun `the area is the own half less its margins`() {
        val size = 141.5 * 0.0254
        assertTrue(red.contains(1.0, 1.0))
        assertFalse("across the center line", red.contains(size / 2 + 0.01, 1.0))
        assertFalse("inside the center margin", red.contains(size / 2 - 0.29, 1.0))
        assertTrue(red.contains(size / 2 - 0.31, 1.0))
        assertFalse("against the wall", red.contains(0.10, 1.0))
        assertFalse("outside the FIELD", red.contains(1.0, size + 0.2))
        // Blue is red turned half a turn about the middle of the FIELD.
        for ((x, y) in listOf(1.0 to 1.0, 0.2 to 3.3, 1.49 to 0.16, 1.51 to 2.0)) {
            assertEquals(red.contains(x, y), blue.contains(size - x, size - y))
        }
        assertFalse(blue.contains(1.0, 1.0))
    }

    @Test
    fun `each alliance starts and parks inside its own area and not in the other's`() {
        // Start and close parking spot of the red preload-park auto; blue is 141.5 minus each.
        for ((x, y) in listOf(58.4934 to 6.6, 11.3267 to 94.1791)) {
            val r = PedroFrame.toTracker(x, y, 0.0)
            val b = PedroFrame.toTracker(141.5 - x, 141.5 - y, 0.0)
            val robotRed = limits(red).robotArea
            val robotBlue = limits(blue).robotArea
            assertTrue(robotRed.contains(r.x, r.y))
            assertTrue(robotBlue.contains(b.x, b.y))
            assertFalse(robotBlue.contains(r.x, r.y))
            assertFalse(robotRed.contains(b.x, b.y))
        }
    }

    // ---------------------------------------------------------------- budget
    @Test
    fun `the budget is what is left of the period after the reserve, capped`() {
        assertEquals(8.0, ChaseBudget.forPeriod(elapsedS = 4.0, reserveS = 8.0, mostS = 8.0), 1e-12)
        assertEquals(5.0, ChaseBudget.forPeriod(elapsedS = 17.0, reserveS = 8.0, mostS = 8.0), 1e-12)
        assertEquals(0.0, ChaseBudget.forPeriod(elapsedS = 23.0, reserveS = 8.0, mostS = 8.0), 1e-12)
        assertEquals(0.0, ChaseBudget.forPeriod(elapsedS = 29.0, reserveS = 8.0, mostS = 8.0), 1e-12)
        assertEquals(0.0, ChaseBudget.forPeriod(elapsedS = 1.0, reserveS = 8.0, mostS = -1.0), 1e-12)
    }

    // ------------------------------------------------------- end conditions
    @Test
    fun `it ends when the time is used up`() {
        val s = ChaseSession(limits(budgetS = 3.0))
        s.start(100.0)
        assertEquals(ChaseEnd.RUNNING, s.step(102.9, 1.0, 1.0, true, emptyList()))
        assertEquals(ChaseEnd.OUT_OF_TIME, s.step(103.0, 1.0, 1.0, true, emptyList()))
        assertEquals("it stays ended", ChaseEnd.OUT_OF_TIME, s.step(103.1, 1.0, 1.0, true, emptyList()))
    }

    @Test
    fun `a budget of zero ends it before it begins`() {
        val s = ChaseSession(limits(), budgetS = 0.0)
        s.start(5.0)
        assertFalse(s.running)
        assertEquals(ChaseEnd.OUT_OF_TIME, s.end)
    }

    @Test
    fun `it ends when there was nothing to chase for a while, and a ball in between starts the wait again`() {
        val s = ChaseSession(limits())
        s.start(0.0)
        assertEquals(ChaseEnd.RUNNING, s.step(1.9, 1.0, 1.0, false, emptyList()))
        assertEquals(ChaseEnd.RUNNING, s.step(1.95, 1.0, 1.0, true, emptyList()))
        assertEquals(ChaseEnd.RUNNING, s.step(3.9, 1.0, 1.0, false, emptyList()))
        assertEquals(ChaseEnd.NOTHING_TO_CHASE, s.step(3.96, 1.0, 1.0, false, emptyList()))
    }

    @Test
    fun `it ends when the robot is outside its area by more than the slack`() {
        val s = ChaseSession(limits())
        s.start(0.0)
        val edge = red.xMax
        assertEquals(ChaseEnd.RUNNING, s.step(0.1, edge + 0.14, 1.0, true, emptyList()))
        assertEquals(ChaseEnd.LEFT_AREA, s.step(0.2, edge + 0.16, 1.0, true, emptyList()))
    }

    @Test
    fun `it ends when enough balls were collected`() {
        val s = ChaseSession(limits(maxBalls = 2))
        s.start(0.0)
        // Ball 1 comes to the intake and is then gone from the map; so does ball 2.
        s.step(0.1, 1.0, 1.0, true, listOf(ball(1, 1.3, 1.0), ball(2, 1.2, 1.6)))
        assertEquals(ChaseEnd.RUNNING, s.step(0.2, 1.0, 1.0, true, listOf(ball(2, 1.2, 1.6))))
        assertEquals(1, s.pickups.collected)
        s.step(0.3, 1.0, 1.4, true, listOf(ball(2, 1.2, 1.6)))
        assertEquals(ChaseEnd.ENOUGH_BALLS, s.step(0.4, 1.0, 1.4, false, emptyList()))
        assertEquals(2, s.pickups.collected)
    }

    @Test
    fun `no limit on balls when it is zero`() {
        val s = ChaseSession(limits(maxBalls = 0))
        s.start(0.0)
        for (i in 1..6) {
            s.step(i * 0.1, 1.0, 1.0, true, listOf(ball(i, 1.2, 1.0)))
            assertEquals(ChaseEnd.RUNNING, s.step(i * 0.1 + 0.05, 1.0, 1.0, true, emptyList()))
        }
        assertEquals(6, s.pickups.collected)
    }

    // ---------------------------------------------------------------- pickups
    @Test
    fun `a ball counts when it was at the intake and then gone, not when it was far or driven away from`() {
        val c = PickupCounter(0.35)
        c.update(1.0, 1.0, listOf(ball(1, 2.0, 1.0)))
        c.update(1.0, 1.0, emptyList())
        assertEquals("a far ball that vanished was not collected", 0, c.collected)
        c.update(1.0, 1.0, listOf(ball(2, 1.3, 1.0)))
        c.update(2.2, 1.0, listOf(ball(2, 1.3, 1.0))) // the robot drove off and the ball is still there
        c.update(2.2, 1.0, emptyList())
        assertEquals("a ball that was left behind was not collected", 0, c.collected)
        c.update(1.0, 1.0, listOf(ball(3, 1.3, 1.0)))
        c.update(1.1, 1.0, emptyList())
        c.update(1.1, 1.0, emptyList())
        assertEquals("counted once", 1, c.collected)
    }

    // --------------------------------------------- the aim stays in the area
    private class Scene(val robot: TrackerPose, val balls: List<Pair<Double, Double>>) {
        val intrinsics = CameraIntrinsics.GLOBAL_SHUTTER_720P
        val mount = CameraMount(x = 0.15, y = 0.0, z = 0.28, pitchRad = Math.toRadians(28.0))
        val cfg = TrackerConfig.biobuzz()
        private val r = 1.4 * FieldFrame.INCH
        private val camera = Projector(intrinsics, mount, r, 4.0)
        private var seq = 0L
        var frame: FrameBalls? = null
        val dog = AutoDogPipeline(intrinsics, mount, cfg, TargetingConfig(), ChaseMode.of("ball"), { frame },
            viewRangeM = { 2.5 }, maxTargetAgeS = { 0.25 })

        /** One camera frame at time [t] with every ball of the scene in it. */
        fun shoot(t: Double) {
            camera.setPose(robot.x, robot.y, robot.theta)
            val dets = balls.map { (x, y) ->
                val px = checkNotNull(camera.fieldToPixel(x, y, r)) { "ball at $x, $y is not in view" }
                PixelDetection(px[0], px[1], 'Y')
            }
            frame = FrameBalls(++seq, t, true, 0.0, 1.0, dets, emptyList())
        }
    }

    @Test
    fun `a ball outside the area is never the aim, even when it is the closest`() {
        // The robot on red's half looks at the center line. One POLLEN lies across the margin, 0.65 m
        // ahead; one lies on red's half, 0.71 m away to the left.
        val scene = Scene(TrackerPose(0.9, 1.0, 0.0), listOf(1.55 to 1.0, 1.4 to 1.5))
        val free = Scene(scene.robot, scene.balls)
        val eyes = PedroDogEyes({ Pose(0.9 / 0.0254, 1.0 / 0.0254, 0.0) }, scene.dog, red)
        var look: ChaseLook? = null
        var unfenced: Aim? = null
        for (i in 0 until 30) {
            val t = 10.0 + i * 0.02
            scene.shoot(t)
            free.shoot(t)
            look = eyes.look(t + 0.005)
            unfenced = free.dog.update(t + 0.005, 0.9, 1.0, 0.0)
            look.aim?.let { assertTrue("aim at ${it.x}, ${it.y} is outside the area", red.contains(it.x, it.y)) }
        }
        assertEquals("both balls are on the map", 2, look!!.balls.size)
        assertEquals("without the area the closest ball is the aim", 1.55, unfenced!!.x, 0.03)
        assertEquals(1.4, look.aim!!.x, 0.03)
        assertEquals(1.5, look.aim!!.y, 0.03)
        assertEquals(0.9, look.x, 1e-9)
    }

    @Test
    fun `with only balls outside the area there is nothing to chase`() {
        val scene = Scene(TrackerPose(0.9, 1.0, 0.0), listOf(1.55 to 1.0, 1.8 to 1.3))
        val eyes = PedroDogEyes({ Pose(0.9 / 0.0254, 1.0 / 0.0254, 0.0) }, scene.dog, red)
        var look: ChaseLook? = null
        for (i in 0 until 30) {
            scene.shoot(10.0 + i * 0.02)
            look = eyes.look(10.005 + i * 0.02)
            assertNull(look.aim)
        }
        assertEquals(2, look!!.balls.size)
    }

    @Test
    fun `a stalled camera leaves no aim`() {
        val scene = Scene(TrackerPose(0.9, 1.0, 0.0), listOf(1.4 to 1.2))
        for (i in 0 until 20) {
            scene.shoot(10.0 + i * 0.02)
            scene.dog.update(10.005 + i * 0.02, 0.9, 1.0, 0.0)
        }
        assertTrue(scene.dog.aim != null && scene.dog.visionFresh)
        assertNull("the same frame, a second later", scene.dog.update(11.5, 0.9, 1.0, 0.0))
        assertFalse(scene.dog.visionFresh)
    }

    // ------------------------------------------------------ a ball that is pushed
    private fun PushWatch.loops(from: Double, to: Double, id: Int?, d: Double): Boolean {
        var t = from
        while (t < to) { update(t, id, d); t += 0.02 }
        return pushing
    }

    @Test
    fun `a ball that stays at the intake for two seconds is pushed, until reset`() {
        val w = PushWatch(0.35, 2.0)
        assertFalse(w.loops(0.0, 1.9, 7, 0.28))
        assertTrue(w.loops(1.9, 2.1, 7, 0.28))
        assertTrue("it stays given up, also without the ball", w.loops(2.1, 3.0, null, 0.0) && w.loops(3.0, 4.0, 8, 2.0))
        w.reset()
        assertFalse("a new chase has its own two seconds", w.loops(4.0, 5.9, 7, 0.28))
        assertTrue(w.loops(5.9, 6.1, 7, 0.28))
    }

    @Test
    fun `balls that are collected one after another, or not yet reached, are not pushed`() {
        val w = PushWatch(0.35, 2.0)
        for (i in 0 until 5) assertFalse(w.loops(i * 1.5, i * 1.5 + 1.5, i, 0.3))
        assertFalse(w.loops(8.0, 20.0, 9, 0.5))
        assertFalse("off", PushWatch(0.35, 0.0).loops(0.0, 10.0, 1, 0.2))
    }

    @Test
    fun `a pushed ball that drops out of view for a moment still counts`() {
        val w = PushWatch(0.35, 2.0)
        w.loops(0.0, 1.0, 7, 0.28)
        w.loops(1.0, 1.2, null, 0.0)
        assertTrue(w.loops(1.2, 2.1, 7, 0.28))
    }

    // ------------------------------------------------------ a blocked robot
    private val push = DrivePower(0.3, 0.0, 0.0)
    private fun session(): ChaseSession = ChaseSession(limits(budgetS = 30.0)).also { it.start(0.0) }

    @Test
    fun `a blocked robot that faces 180 degrees is blocked too, although its heading flips sign`() {
        val s = session()
        var end = ChaseEnd.RUNNING
        for (i in 1..60) if (end == ChaseEnd.RUNNING) end = s.step(i * 0.05, 0.5, 1.0, true, emptyList(), if (i % 2 == 0) 3.14 else -3.14, push)
        assertEquals(ChaseEnd.STALLED, end)
    }

    @Test
    fun `a robot driven at a ball that does not move for 1_5 s is blocked`() {
        val s = session()
        var end = ChaseEnd.RUNNING
        var t = 0.0
        while (end == ChaseEnd.RUNNING && t < 5.0) {
            t += 0.05
            end = s.step(t, 0.5 + 0.001 * t, 1.0, true, emptyList(), 0.0, push)
        }
        assertEquals(ChaseEnd.STALLED, end)
        assertEquals(1.5, t, 0.06)
    }

    @Test
    fun `a robot that keeps moving, or turns, is not blocked`() {
        val s = session()
        for (i in 1..200) assertEquals(ChaseEnd.RUNNING, s.step(i * 0.05, 0.5 + 0.04 * i * 0.05, 1.0, true, emptyList(), 0.0, push))
        val turning = session()
        for (i in 1..100) assertEquals(ChaseEnd.RUNNING, turning.step(i * 0.05, 0.5, 1.0, true, emptyList(), 0.5 * i * 0.05, DrivePower(0.0, 0.0, 0.4)))
    }

    @Test
    fun `no power, or no aim, is not blocked`() {
        val still = session()
        for (i in 1..100) assertEquals(ChaseEnd.RUNNING, still.step(i * 0.05, 0.5, 1.0, true, emptyList(), 0.0, DrivePower.STOP))
        val looking = session()
        for (i in 1..100) assertEquals(ChaseEnd.RUNNING, looking.step(i * 0.05, 0.5, 1.0, false, emptyList(), 0.0, DrivePower(0.0, 0.0, 0.25)).let {
            if (it == ChaseEnd.NOTHING_TO_CHASE) ChaseEnd.RUNNING else it
        })
    }

    @Test
    fun `the clock starts again when the robot is let go and driven again`() {
        val s = session()
        for (i in 1..20) s.step(i * 0.05, 0.5, 1.0, true, emptyList(), 0.0, push)
        // One second of rest, no power: the stall clock stands at zero.
        for (i in 21..40) s.step(i * 0.05, 0.5, 1.0, true, emptyList(), 0.0, DrivePower.STOP)
        for (i in 41..65) assertEquals(ChaseEnd.RUNNING, s.step(i * 0.05, 0.5, 1.0, true, emptyList(), 0.0, push))
    }

    @Test
    fun `a limit of 0 never calls a robot blocked`() {
        val s = ChaseSession(ChaseLimits(red, budgetS = 30.0, stallS = 0.0)).also { it.start(0.0) }
        for (i in 1..400) assertEquals(ChaseEnd.RUNNING, s.step(i * 0.05, 0.5, 1.0, true, emptyList(), 0.0, push))
    }
}
