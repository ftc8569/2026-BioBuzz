package org.firstinspires.ftc.teamcode.autos.old

import com.pedropathing.config.ConfigVar
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Func
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.autos.AutoTurretFixture
import org.firstinspires.ftc.teamcode.autos.stubAutoFollower
import org.firstinspires.ftc.teamcode.autos.stubAutoPinpoint
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.junit.Assert.*
import org.junit.Test
import org.mockito.ArgumentCaptor
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

class BioBuzzRed1_5Test {
    private class Rig(blue: Boolean) {
        var now = 0L
        val auto = if (blue) BioBuzzAutoBlue { now } else BioBuzzRed1_5(false) { now }
        val follower = mock(Follower::class.java)
        val map = mock(HardwareMap::class.java)
        val hub = mock(LynxModule::class.java)
        var shotReady = false
        val paths = mutableListOf<Path>()
        var following = false
        var intakePower = 0.0
        var startPose: Pose? = null
        init {
            stubAutoPinpoint(map)
            `when`(map.getAll(LynxModule::class.java)).thenReturn(listOf(hub))
            `when`(hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.OFF)
            Follower::class.java.getField("holdEnd").apply { isAccessible = true }
                .set(follower, ConfigVar.of(true))
            `when`(follower.following()).thenAnswer { following }
            `when`(follower.pose()).thenAnswer { startPose }
            doAnswer { startPose = it.getArgument(0); null }.`when`(follower).setPose(any(Pose::class.java))
            doAnswer { paths += it.getArgument<Path>(0); following = true; null }
                .`when`(follower).follow(any(Path::class.java))
            auto.hardwareMap = map
            auto.telemetry = mock(Telemetry::class.java)
        }
        fun tick() = auto.loop()
        fun reachEndpoint() {
            val path = paths.last()
            val end = path.endPose()
            startPose = Pose(end.x(), end.y(), path.heading(1.0))
            following = false
        }
        fun finishShot() {
            val pathsBeforeShot = paths.size
            shotReady = true
            tick()
            now += 200_000_000L
            tick()
            assertEquals(1.0, intakePower, 0.0)
            now += 999_000_000L
            tick()
            assertEquals(1.0, intakePower, 0.0)
            now += 1_000_000L
            tick()
            assertEquals(0.0, intakePower, 0.0)
            assertEquals(pathsBeforeShot, paths.size)
            tick()
            assertEquals(pathsBeforeShot + 1, paths.size)
            shotReady = false
        }
        fun until(condition: () -> Boolean) {
            repeat(12) { if (condition()) return; tick() }
            assertTrue("Auto did not reach the expected step", condition())
        }
    }

    private fun withAuto(blue: Boolean = false, test: (Rig) -> Unit) {
        val rig = Rig(blue)
        mockConstruction(ShooterSubsystem::class.java) { shooter, _ ->
            `when`(shooter.feedReady).thenAnswer { rig.shotReady }
            `when`(shooter.blockerOpen).thenAnswer { rig.shotReady }
            `when`(shooter.blockerOpenIssued).thenAnswer { rig.shotReady }
        }.use {
            mockConstruction(IntakeSubsystem::class.java) { intake, _ ->
                doAnswer { rig.intakePower = it.getArgument(0); null }
                    .`when`(intake).setPower(anyDouble())
                doAnswer { rig.intakePower = 0.0; null }.`when`(intake).forceStop()
            }.use {
                mockStatic(Constants::class.java).use { factory ->
                    stubAutoFollower(factory, rig.map, rig.follower)
                    AutoTurretFixture(rig.map, rig.auto).use { turret ->
                        try {
                            rig.auto.init()
                            turret.reference()
                            test(rig)
                        } finally { rig.auto.stop() }
                    }
                }
            }
        }
    }

    @Test fun `shoot then collect on path one drive path two shoot then drive path three`() = withAuto { rig ->
        rig.auto.start()
        assertEquals(58.4934, rig.startPose!!.x(), 1e-9)
        assertEquals(9.0389, rig.startPose!!.y(), 1e-9)
        repeat(3) { rig.tick() }
        assertTrue(rig.paths.isEmpty())
        rig.finishShot()
        assertEquals(1.0, rig.intakePower, 0.0)
        // Reaching the curve's parametric end alone must not advance the routine.
        `when`(rig.follower.atParametricEnd()).thenReturn(true)
        repeat(3) { rig.tick() }
        assertEquals(1, rig.paths.size)
        rig.reachEndpoint()
        rig.until { rig.paths.size == 2 }
        assertEquals(0.0, rig.intakePower, 0.0)
        rig.reachEndpoint()
        repeat(4) { rig.tick() }
        assertEquals(2, rig.paths.size)
        assertEquals(0.0, rig.intakePower, 0.0)
        rig.finishShot()
        assertEquals(0.0, rig.intakePower, 0.0)

        val (one, two, three) = rig.paths
        assertEquals(10.7034, one.get(1.0).x(), 1e-9)
        assertEquals(8.5727, one.get(1.0).y(), 1e-9)
        assertEquals(34.50185, one.get(0.5).x(), 1e-9)
        assertEquals(10.8717, one.get(0.5).y(), 1e-9)
        assertAngle(-90.0, one.heading(0.0))
        assertAngle(-165.0, one.heading(1.0))
        assertEquals(33.92818671875, two.get(0.25).x(), 1e-9)
        assertEquals(58.101080859375, two.get(0.25).y(), 1e-9)
        assertEquals(36.2916875, two.get(0.5).x(), 1e-9)
        assertEquals(100.91414375, two.get(0.5).y(), 1e-9)
        assertAngle(-115.0, two.heading(0.0))
        assertAngle(90.0, two.heading(1.0))
        assertEquals(46.6136, three.get(0.5).x(), 1e-9)
        assertEquals(121.822525, three.get(0.5).y(), 1e-9)
        assertEquals(12.3128, three.get(1.0).x(), 1e-9)
        assertEquals(115.8693, three.get(1.0).y(), 1e-9)
        // Reverse tangent faces opposite the initial curve derivative.
        assertAngle(Math.toDegrees(atan2(119.3084 - 132.804, 57.986 - 58.1696)) + 180,
            three.heading(0.0))
        rig.reachEndpoint()
        repeat(4) { rig.tick() }
        assertEquals(3, rig.paths.size)
        assertEquals(0.0, rig.intakePower, 0.0)
        verify(rig.hub).bulkCachingMode = LynxModule.BulkCachingMode.OFF
        clearInvocations(rig.follower)
        rig.tick()
        verifyNoInteractions(rig.follower)
    }

    @Test fun `cancel during collection stops intake and follower`() = withAuto { rig ->
        rig.auto.start()
        rig.finishShot()
        assertEquals(1.0, rig.intakePower, 0.0)
        rig.auto.stop()
        assertEquals(0.0, rig.intakePower, 0.0)
        verify(rig.follower, atLeastOnce()).stop()
    }

    @Test fun `early Pedro completion aborts collection without advancing to the next path`() = withAuto { rig ->
        rig.auto.start()
        rig.finishShot()
        rig.following = false
        rig.tick()
        assertEquals(1, rig.paths.size)
        assertEquals(0.0, rig.intakePower, 0.0)
        verify(rig.follower, atLeastOnce()).stop()
        verify(rig.hub).bulkCachingMode = LynxModule.BulkCachingMode.OFF
    }

    @Test fun `stalled collection stops intake and drive at the path deadline`() = withAuto { rig ->
        rig.auto.start()
        rig.finishShot()
        rig.now += 7_999_000_000L
        rig.tick()
        assertEquals(1.0, rig.intakePower, 0.0)
        rig.now += 1_000_000L
        rig.tick()
        assertEquals(1, rig.paths.size)
        assertEquals(0.0, rig.intakePower, 0.0)
        verify(rig.follower, atLeastOnce()).stop()
        verify(rig.hub).bulkCachingMode = LynxModule.BulkCachingMode.OFF
    }

    @Test fun `each control frame clears the hub cache and stop restores its mode`() = withAuto { rig ->
        rig.auto.start()
        verify(rig.hub).bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        clearInvocations(rig.hub, rig.follower)

        repeat(3) { rig.tick() }
        val calls = inOrder(rig.hub, rig.follower)
        repeat(3) {
            calls.verify(rig.hub).clearBulkCache()
            calls.verify(rig.follower).update()
        }
        verify(rig.hub, times(3)).clearBulkCache()

        rig.auto.stop()
        verify(rig.hub).bulkCachingMode = LynxModule.BulkCachingMode.OFF
    }

    @Test fun `telemetry reads the latest pose when transmitted`() = withAuto { rig ->
        rig.auto.start()
        val x = ArgumentCaptor.forClass(Func::class.java)
        verify(rig.auto.telemetry).addData(eq("X (in)"), x.capture())
        clearInvocations(rig.auto.telemetry, rig.follower)

        repeat(3) { rig.tick() }
        verify(rig.follower, times(3)).update()
        verifyNoInteractions(rig.auto.telemetry)

        rig.startPose = Pose(12.0, 34.0, 0.0)
        assertEquals(12.0, x.value.value())
    }

    @Test fun `blue rotates all three red curves and headings while preserving the sequence`() {
        var redStart: Pose? = null
        var redPaths: List<Path> = emptyList()
        withAuto { rig ->
            advanceToThirdPath(rig)
            redStart = rig.paths.first().get(0.0)
            redPaths = rig.paths.toList()
        }
        withAuto(blue = true) { rig ->
            advanceToThirdPath(rig)
            val blueStart = rig.paths.first().get(0.0)
            assertEquals(83.0066, blueStart.x(), 1e-9)
            assertEquals(132.4611, blueStart.y(), 1e-9)
            assertAngle(90.0, rig.paths.first().heading(0.0))
            assertEquals(141.5 - redStart!!.x(), blueStart.x(), 1e-9)
            for ((red, blue) in redPaths.zip(rig.paths)) {
                for (t in listOf(0.0, 0.25, 0.5, 0.75, 1.0)) {
                    assertEquals(141.5 - red.get(t).x(), blue.get(t).x(), 1e-9)
                    assertEquals(141.5 - red.get(t).y(), blue.get(t).y(), 1e-9)
                    assertAngle(Math.toDegrees(red.heading(t)) + 180.0, blue.heading(t))
                }
            }
        }
    }

    private fun advanceToThirdPath(rig: Rig) {
        rig.auto.start()
        repeat(3) { rig.tick() }
        assertTrue(rig.paths.isEmpty())
        rig.finishShot()
        assertEquals(1.0, rig.intakePower, 0.0)
        rig.reachEndpoint()
        rig.until { rig.paths.size == 2 }
        assertEquals(0.0, rig.intakePower, 0.0)
        rig.reachEndpoint()
        repeat(4) { rig.tick() }
        assertEquals(2, rig.paths.size)
        rig.finishShot()
        assertEquals(0.0, rig.intakePower, 0.0)
    }

    private fun assertAngle(degrees: Double, actual: Double) {
        val difference = actual - Math.toRadians(degrees)
        assertEquals(0.0, atan2(sin(difference), cos(difference)), 1e-9)
    }
}
