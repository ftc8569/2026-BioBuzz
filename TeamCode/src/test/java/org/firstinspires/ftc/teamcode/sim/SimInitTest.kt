package org.firstinspires.ftc.teamcode.sim

import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot

/**
 * The match TeleOp's own INIT, START and STOP, run through BioBuzzTeleOp.runOpMode as the SDK
 * does (see [SimTeleOpRun] for what is real and what is not). The robot is set down at (30, 30) facing +y.
 */
class SimInitTest {
    private val start = SimPose(30.0, 30.0, Math.PI / 2)

    private fun world() = SimWorld(SimParams(), start)

    private fun SimTeleOpRun.motorsNeverMoved() = hardware.peakPower.filterValues { it != 0.0 }.keys
    private fun SimTeleOpRun.motorsOff() = world.motors.values.all { it.power == 0.0 }

    private fun <T> withTuning(block: () -> T): T {
        val settle = AutoDogTuning.camSettleS
        try { return block() } finally { AutoDogTuning.camSettleS = settle }
    }

    @Test fun `init waits with nothing moving, then START drives and STOP ends cleanly`() {
        val w = world()
        SimTeleOpRun(w).use { run ->
            var atStart: Triple<Set<String>, Int, SimPose>? = null
            val error = run.run(startWhen = { it.world.t >= 1.5 }, stopAt = 4.0) { t ->
                // The driver leans on the sticks and holds the shooter button through INIT.
                val driving = startedAt != null
                g1.left_stick_y = if (!driving || t < 2.5) -1f else -0.5f
                g1.right_bumper = !driving
                if (!driving) atStart = Triple(motorsNeverMoved(), hardware.blockerWrites, world.pose)
            }
            assertNull("runOpMode failed: $error", error)
            assertEquals(listOf("preInit", "postInit", "waitLoop", "preStartButtonPressed", "postStartButtonPressed", "loop", "preStop", "postStop"),
                run.lifecycle)
            assertTrue("INIT ran for its 1.5 s: ${run.waitPasses} passes", run.waitPasses in 90..120)
            assertTrue("the TeleOp wired its subsystems in INIT",
                run.op.components.any { it.javaClass.simpleName == "SubsystemComponent" })
            assertNotNull(run.shooter)

            val (moved, blocker, pose) = checkNotNull(atStart)
            assertEquals("no motor was given any power in INIT", emptySet<String>(), moved)
            assertEquals("the blocker servo was not moved in INIT", 0, blocker)
            assertEquals(start.x, pose.x, 1e-9)
            assertEquals(start.y, pose.y, 1e-9)

            assertTrue("drove forward after START: ${w.pose}", w.pose.y > start.y + 15 && Math.abs(w.pose.x - start.x) < 1)
            assertTrue("the loop ran", run.loopPasses > 50)
            assertTrue("every motor is off after STOP", run.motorsOff())
            assertTrue("the blocker is closed or unused after STOP", (w.blockerCommand ?: SimWorld.BLOCKER_CLOSED) == SimWorld.BLOCKER_CLOSED)
        }
    }

    @Test fun `the ball camera locks its exposure, gain and white balance in INIT after settling`() = withTuning {
        AutoDogTuning.camSettleS = 0.4
        val w = world()
        SimTeleOpRun(w, SimRobotConfig(ballCamera = true)).use { run ->
            val webcam = checkNotNull(run.webcam)
            var untouchedWhileSettling = true
            var firstAt = -1.0
            var lockedAfter = -1.0
            var lockedBeforeStart = false
            var movedInInit: Set<String>? = null
            val error = run.run(startWhen = { webcam.calls.size >= 5 }) {
                if (firstAt < 0) firstAt = world.t
                if (lockedAfter < 0 && webcam.calls.isNotEmpty()) {
                    lockedAfter = world.t - firstAt
                    lockedBeforeStart = startedAt == null
                }
                if (lockedAfter < 0) untouchedWhileSettling = webcam.calls.isEmpty()
                if (startedAt != null && movedInInit == null) movedInInit = motorsNeverMoved()
                if (world.t > 30.0) pressStop()
                // A few passes of the loop after START, then STOP.
                if (startedAt != null && loopPasses > 20) pressStop()
            }
            assertNull("runOpMode failed: $error", error)
            assertEquals("the controls that the camera chose are the ones held", listOf(
                "exposure Manual", "exposure 8000 us", "gain 40", "white balance MANUAL", "white balance 4500 K"), webcam.calls)
            assertTrue("locked in INIT, not after START", lockedBeforeStart)
            assertTrue("not before the 0.4 s of streaming: $lockedAfter s", lockedAfter in 0.38..0.45)
            assertTrue(untouchedWhileSettling)
            assertEquals(1, webcam.opened)
            assertTrue("the camera is closed at STOP", webcam.closed)
            assertTrue(run.motorsOff())
            assertEquals("nothing moved in INIT", emptySet<String>(), movedInInit)
        }
    }

    @Test fun `a camera that is not streaming is left alone and the TeleOp still starts`() = withTuning {
        AutoDogTuning.camSettleS = 0.0
        SimTeleOpRun(world(), SimRobotConfig(ballCamera = true), SimBallWebcam(streaming = false)).use { run ->
            val error = run.run(startWhen = { it.world.t >= 1.0 }, stopAt = 2.0)
            assertNull("runOpMode failed: $error", error)
            assertEquals(emptyList<String>(), checkNotNull(run.webcam).calls)
            assertTrue(run.webcam!!.closed)
            assertTrue(run.loopPasses > 10)
        }
    }

    @Test fun `with no ball camera and no Limelight the TeleOp starts and drives`() {
        val w = world()
        SimTeleOpRun(w).use { run ->
            val error = run.run(startWhen = { it.world.t >= 1.0 }, stopAt = 3.0) {
                g1.left_stick_y = if (startedAt != null) -0.6f else 0f
                g2.a = startedAt != null
            }
            assertNull("runOpMode failed: $error", error)
            assertTrue("it drives", w.pose.y > start.y + 10)
            assertEquals("OFF: no ball camera", run.telemetry["Auto dog (hold G2 A)"])
            assertTrue(run.motorsOff())
        }
    }

    @Test fun `the missing Limelight is named in the detailed telemetry`() {
        SimTeleOpRun(world()).use { run ->
            val error = run.run(startWhen = { it.world.t >= 0.5 }, stopAt = 3.0) { t ->
                // Right stick button: detailed telemetry, which has the vision rows.
                g1.right_stick_button = startedAt != null && t in 0.7..0.9
            }
            assertNull("runOpMode failed: $error", error)
            assertEquals("Configure USB camera as limelight", run.telemetry["Vision status"])
        }
    }

    @Test fun `STOP in INIT leaves every motor off, the blocker alone, and closes the camera`() {
        val w = world()
        SimTeleOpRun(w, SimRobotConfig(ballCamera = true)).use { run ->
            val error = run.run(stopAt = 1.0) {
                g1.left_stick_y = -1f
                g1.right_bumper = true
                g2.a = true
            }
            assertNull("runOpMode failed: $error", error)
            assertEquals(listOf("preInit", "postInit", "waitLoop", "preStop", "postStop"), run.lifecycle)
            assertNull("START was never pressed", run.startedAt)
            assertEquals(0, run.loopPasses)
            assertTrue("INIT ran until STOP: ${run.waitPasses} passes", run.waitPasses in 55..75)
            assertEquals(emptySet<String>(), run.motorsNeverMoved())
            assertTrue(run.motorsOff())
            assertEquals("the blocker servo was never told anything", 0, run.hardware.blockerWrites)
            assertNull(w.blockerCommand)
            assertTrue("the camera is closed", checkNotNull(run.webcam).closed)
            assertEquals(start.x, w.pose.x, 1e-9)
            assertEquals(start.y, w.pose.y, 1e-9)
        }
    }

    @Test fun `STOP the moment INIT is done never reaches the wait loop's work or START`() {
        SimTeleOpRun(world(), SimRobotConfig(ballCamera = true)).use { run ->
            var pressed = false
            val error = run.run { if (!pressed) { pressed = true; pressStop() } }
            assertNull("runOpMode failed: $error", error)
            assertEquals(listOf("preInit", "postInit", "preStop", "postStop"), run.lifecycle)
            assertEquals(0, run.waitPasses)
            assertTrue(run.motorsOff())
            assertEquals(emptySet<String>(), run.motorsNeverMoved())
            assertEquals(0, run.hardware.blockerWrites)
            assertTrue(checkNotNull(run.webcam).closed)
        }
    }

    @Test fun `a missing device is named and every motor stays off`() {
        listOf("shooter1", "shooter2", "blocker", "driveFL", "driveBR", "intake1", "intake2", "pinpoint").forEach { name ->
            val w = world()
            SimTeleOpRun(w, SimRobotConfig(missing = setOf(name))).use { run ->
                val error = run.run(startWhen = { true }, stopAt = 2.0) { g1.left_stick_y = -1f }
                assertNotNull("$name: INIT did not fail", error)
                assertTrue("$name: the error names it: ${error?.message}", error?.message?.contains("\"$name\"") == true)
                assertEquals("$name: nothing after the failed INIT", emptyList<String>(), run.lifecycle - "preInit")
                assertEquals("$name: no motor was moved", emptySet<String>(), run.motorsNeverMoved())
                assertTrue("$name: every motor is off", run.motorsOff())
                assertEquals("$name: the blocker servo was not moved", 0, run.hardware.blockerWrites)
                assertEquals(0, run.waitPasses)
                assertEquals(0, run.loopPasses)
                assertTrue("$name: the robot stood still", hypot(w.pose.x - start.x, w.pose.y - start.y) < 1e-9)
            }
        }
    }

    @Test fun `two runs of the same INIT and drive are the same`() {
        fun once(): List<Any> {
            val w = world()
            SimTeleOpRun(w).use { run ->
                run.run(startWhen = { it.world.t >= 1.0 }, stopAt = 3.0) { g1.left_stick_y = if (startedAt != null) -0.5f else 0f }
                return listOf(w.pose, w.t, run.waitPasses, run.loopPasses, run.lifecycle)
            }
        }
        assertEquals(once(), once())
    }
}
