package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.junit.Assert.assertEquals
import org.junit.BeforeClass
import org.junit.Test
import org.mockito.ArgumentCaptor
import org.mockito.ArgumentMatchers.any
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.atLeastOnce
import org.mockito.Mockito.clearInvocations
import org.mockito.Mockito.inOrder
import org.mockito.Mockito.mock
import org.mockito.Mockito.mockStatic
import org.mockito.Mockito.never
import org.mockito.Mockito.verify
import org.mockito.Mockito.`when`

/**
 * The whole test routine on mocked hardware, with no ball camera (it cannot open off the robot):
 * the shot gives up, the dog looks around and finds nothing, and the robot drives a new path to
 * the parking spot from where it then is.
 */
class AutoDogTestAutoTest {
    companion object {
        // The detector makes OpenCV matrices when it is built; on the robot the SDK has loaded OpenCV by then.
        @BeforeClass
        @JvmStatic
        fun loadOpenCv() = nu.pattern.OpenCV.loadLocally()
    }

    @Test fun `red shoots, looks for balls, finds none, and parks along a path from where it is`() = run(blue = false)

    @Test fun `blue does the same on the other half`() = run(blue = true)

    @Test fun `after chasing a ball red drives back, shoots, and parks when the time for it comes`() =
        run(blue = false, chased = true)

    @Test fun `after chasing a ball blue does the same`() = run(blue = true, chased = true)

    @Test fun `the search turns the camera from the wall to the own half first`() {
        for (blue in listOf(false, true)) {
            val auto: AutoDogTestAuto = if (blue) BlueAutoDogTest { 0L } else RedAutoDogTest { 0L }
            val start = auto.startingPose()
            val heading = start.heading() + Math.signum(AutoDogTuning.autoSearchTurn) * Math.PI / 2
            val x = start.x() + 10 * Math.cos(heading) // 10 in ahead of the robot after a quarter turn
            assertEquals("blue=$blue", blue, x > 141.5 / 2)
            assertEquals("away from the center line", 10.0, Math.abs(x - start.x()), 1e-6)
            assertEquals(blue, x > start.x())
        }
    }

    private fun run(blue: Boolean, chased: Boolean = false) {
        fun coordinate(red: Double) = if (blue) 141.5 - red else red
        val follower = mock(Follower::class.java)
        val map = mock(HardwareMap::class.java)
        val hub = mock(LynxModule::class.java)
        `when`(map.getAll(LynxModule::class.java)).thenReturn(listOf(hub))
        `when`(hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.OFF)
        val motors = listOf("shooter1", "shooter2", "intake1", "intake2").associateWith { mock(DcMotorEx::class.java) }
        val profile = mock(MotorConfigurationType::class.java)
        `when`(profile.ticksPerRev).thenReturn(28.0)
        for ((name, motor) in motors) {
            `when`(map.get(DcMotorEx::class.java, name)).thenReturn(motor)
            `when`(motor.motorType).thenReturn(profile)
        }
        `when`(map.get(Servo::class.java, "blocker")).thenReturn(mock(Servo::class.java))
        // The robot stays at its starting pose: the mocked follower does not move it.
        val start = Pose(coordinate(58.4934), coordinate(6.6), 0.0)
        `when`(follower.pose()).thenReturn(start)
        `when`(follower.isBusy).thenReturn(true)
        var now = 0L
        val auto: AutoDogTestAuto = if (blue) BlueAutoDogTest { now } else RedAutoDogTest { now }
        assertEquals(
            "Auto Dog TEST: ${if (blue) "blue" else "red"} preload, chase, shoot, park",
            auto.javaClass.getAnnotation(Autonomous::class.java).name)
        auto.hardwareMap = map
        auto.telemetry = mock(Telemetry::class.java)

        mockStatic(Constants::class.java).use { constants ->
            constants.`when`<Follower> { Constants.create(map) }.thenReturn(follower)
            auto.init()
        }
        // An auto that failed in INIT says so on the telemetry and does nothing after: show why here.
        val failed = ArgumentCaptor.forClass(Any::class.java)
        verify(auto.telemetry, org.mockito.Mockito.atLeast(0)).addData(org.mockito.ArgumentMatchers.eq("Auto error"), failed.capture())
        assertEquals("INIT failed", emptyList<Any>(), failed.allValues)
        // The missing camera is on the Driver Station before START, not only after it.
        auto.init_loop()
        verify(auto.telemetry).addData(org.mockito.ArgumentMatchers.eq("Ball camera"),
            org.mockito.ArgumentMatchers.startsWith("PROBLEM") as Any?)
        auto.start()
        auto.loop()
        // The shooter never reaches speed: the shot gives up after 7 s, as in the preload-park autos.
        now = 6_999_000_000L
        auto.loop()
        verify(follower, never()).manual(anyDouble(), anyDouble(), anyDouble())
        now = 7_000_000_000L
        auto.loop()
        // The chase has the follower now: manual mode, and a turn on the spot to look for balls.
        verify(follower).manual(0.0, 0.0, 0.0)
        now += 100_000_000L
        auto.loop()
        verify(follower).manual(0.0, 0.0, AutoDogTuning.autoSearchTurn)
        verify(follower, never()).follow(any(Path::class.java))
        for (name in listOf("intake1", "intake2")) verify(motors.getValue(name), atLeastOnce()).power = AutoDogTuning.intakePower

        if (chased) {
            // As if a ball had been the aim; the robot is now somewhere else on its half.
            val dog = AutoDogTestAuto::class.java.getDeclaredField("chase").apply { isAccessible = true }.get(auto)
            dog.javaClass.getDeclaredField("chased").apply { isAccessible = true }.setBoolean(dog, true)
            val away = Pose(coordinate(40.0), coordinate(40.0), 0.0)
            `when`(follower.pose()).thenReturn(away)
            clearInvocations(follower, *motors.values.toTypedArray())
            now = 7_000_000_000L + (AutoDogTuning.autoNoBallS * 1e9).toLong()
            auto.loop()
            val back = ArgumentCaptor.forClass(Path::class.java)
            verify(follower).follow(back.capture())
            assertEquals(coordinate(58.4934), back.value.endPose().x(), 1e-6)
            assertEquals(coordinate(6.6), back.value.endPose().y(), 1e-6)
            // Back at the launch spot the shooter spins up.
            `when`(follower.pose()).thenReturn(start)
            `when`(follower.isBusy).thenReturn(false)
            now = 16_000_000_000L
            auto.loop()
            now += 100_000_000L
            auto.loop()
            verify(motors.getValue("shooter1"), atLeastOnce()).power = org.mockito.ArgumentMatchers.doubleThat { it > 0.0 }
            // It never reaches speed. With autoParkReserveS left the shot is cut short and the robot parks.
            clearInvocations(follower, *motors.values.toTypedArray())
            `when`(follower.isBusy).thenReturn(true)
            now = ((30.0 - AutoDogTuning.autoParkReserveS) * 1e9).toLong()
            auto.loop()
            verify(motors.getValue("shooter1"), atLeastOnce()).power = 0.0
            auto.loop()
            val park = ArgumentCaptor.forClass(Path::class.java)
            verify(follower).follow(park.capture())
            assertEquals(coordinate(11.3267), park.value.endPose().x(), 1e-6)
            assertEquals(coordinate(94.1791), park.value.endPose().y(), 1e-6)
            auto.stop()
            return
        }

        // Nothing to chase for autoNoBallS: the dog lets go and the robot starts for the parking spot.
        clearInvocations(follower, *motors.values.toTypedArray())
        now = 7_000_000_000L + (AutoDogTuning.autoNoBallS * 1e9).toLong()
        auto.loop()
        auto.loop() // the second shot is skipped: there is nothing to launch
        val order = inOrder(follower)
        order.verify(follower).stop()
        val parking = ArgumentCaptor.forClass(Path::class.java)
        order.verify(follower).follow(parking.capture())
        assertEquals(start.x(), parking.value.get(0.0).x(), 1e-6)
        assertEquals(start.y(), parking.value.get(0.0).y(), 1e-6)
        assertEquals(coordinate(11.3267), parking.value.endPose().x(), 1e-6)
        assertEquals(coordinate(94.1791), parking.value.endPose().y(), 1e-6)
        for (name in listOf("intake1", "intake2")) verify(motors.getValue(name), atLeastOnce()).power = 0.0

        // The path is done: the routine ends and the hubs go back to their own caching.
        `when`(follower.isBusy).thenReturn(false)
        now += 3_000_000_000L
        auto.loop()
        verify(hub).bulkCachingMode = LynxModule.BulkCachingMode.OFF
        clearInvocations(follower)
        auto.loop()
        verify(follower, never()).update()
    }
}
