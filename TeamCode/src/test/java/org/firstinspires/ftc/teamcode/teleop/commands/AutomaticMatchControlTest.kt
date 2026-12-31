package org.firstinspires.ftc.teamcode.teleop.commands

import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim
import org.firstinspires.ftc.teamcode.teleop.vision.HiveColor
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.vision.HiveCameraMount
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import org.firstinspires.ftc.teamcode.vision.SnapScriptPacket
import org.firstinspires.ftc.teamcode.vision.SnapVisionFrame
import org.firstinspires.ftc.teamcode.vision.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.mockito.Mockito.anyLong
import org.mockito.Mockito.times
import org.mockito.Mockito.mock
import org.mockito.Mockito.`when`
import org.mockito.Mockito.clearInvocations
import org.mockito.Mockito.never
import org.mockito.Mockito.verify

class AutomaticMatchControlTest {
    @Test fun rightTriggerOverridesFullStorageOnlyWhileShooting() {
        val hardware = mock(HardwareMap::class.java)
        `when`(hardware.get(GoBildaPinpointDriver::class.java, "pinpoint"))
            .thenReturn(mock(GoBildaPinpointDriver::class.java))
        for (index in 1..3) {
            val beam = mock(DigitalChannel::class.java)
            `when`(beam.state).thenReturn(false)
            `when`(hardware.tryGet(DigitalChannel::class.java, "pollen$index")).thenReturn(beam)
        }
        val pollen = PollenSensors(hardware, fourthEnabled = false)
        pollen.sample(0)
        pollen.sample(40)
        assertTrue(pollen.full)
        val control = AutomaticMatchControl(hardware, SnapshotLocalizer(), TeleOpVision(null), pollen)
        val collect = ControlSnapshot(right_trigger = 0.5f)
        val shoot = collect.copy(right_bumper = true)
        assertEquals(0.0, control.update(collect, false, false, 0.2), 0.0)
        assertEquals(0.5, control.update(shoot, true, false, 0.2), 0.0)
        assertEquals(0.5, control.update(shoot, true, true, 0.0), 0.0)
        assertEquals(1.0, control.update(shoot.copy(right_trigger = 0f), true, true, 0.0), 0.0)
    }

    private class Shot(val camera: SnapScriptVision? = null) {
        val servos = List(2) { mock(ServoImplEx::class.java) }
        val beams: List<DigitalChannel>
        val vision: TeleOpVision
        val control: AutomaticMatchControl
        private val pollen: PollenSensors
        var now = 0L
        val localizer = SnapshotLocalizer()
        private val shoot = ControlSnapshot(right_bumper = true)

        init {
            val hardware = mock(HardwareMap::class.java)
            val pinpoint = mock(GoBildaPinpointDriver::class.java)
            `when`(pinpoint.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.READY)
            `when`(hardware.get(GoBildaPinpointDriver::class.java, "pinpoint")).thenReturn(pinpoint)
            for ((index, name) in listOf("turretLeft", "turretRight").withIndex()) {
                `when`(hardware.tryGet(Servo::class.java, name)).thenReturn(servos[index])
            }
            for (index in 1..3) {
                val beam = mock(DigitalChannel::class.java)
                `when`(beam.state).thenReturn(index != 1)
                `when`(hardware.tryGet(DigitalChannel::class.java, "pollen$index")).thenReturn(beam)
            }
            beams = (1..3).map { hardware.tryGet(DigitalChannel::class.java, "pollen$it")!! }
            val tip = 0.3
            val cell = checkNotNull(HiveAutoAim.upperLip(HiveColor.BLUE, tip)).point
            val pose = RobotPose(cell.x - 1.0, cell.y, 0.0)
            if (camera != null) {
                vision = TeleOpVision(camera) { now.toDouble() }
            } else {
                vision = mock(TeleOpVision::class.java)
                `when`(vision.redBearing).thenReturn(null)
                `when`(vision.redCenterBearing).thenReturn(null)
                `when`(vision.frame).thenReturn(SnapVisionFrame(
                    packet = SnapScriptPacket(Vec3(0.0, 0.0, 0.0), pose, null, tip, 1.0, false)
                ))
                `when`(vision.fusedFieldPose).thenReturn(pose)
                `when`(vision.poseForAim).thenReturn(pose)
            }

            localizer.capture(MotionState.ofVelocity(Pose.zero(), Velocity(0.0, 2.0, 0.0)))
            pollen = PollenSensors(hardware)
            control = AutomaticMatchControl(hardware, localizer, vision, pollen) { now }
        }

        private fun sample(time: Long) {
            now = time
            pollen.sample(now)
            clearInvocations(*beams.toTypedArray())
            control.sample(now)
            control.samplePinpointReady()
            beams.forEach { verify(it, never()).state }
        }

        fun update(time: Long): Double {
            sample(time)
            return control.update(shoot, true, true, 0.2).also { control.write() }
        }
    }

    @Test fun turnInputLeadsBeforeMotionAndPinpointTracksCoasting() = with(Shot()) {
        control.trackRedHive()
        control.samplePinpointReady(true)
        `when`(vision.redBearing).thenReturn(0.0)
        fun turn(power: Double, omega: Double) {
            localizer.capture(MotionState.ofVelocity(Pose.zero(), Velocity(0.0, 0.0, omega)))
            control.sample(10, power)
            control.update(ControlSnapshot(), false, false, 0.0)
            control.write()
        }
        turn(0.9, 0.0)
        turn(0.0, -2.0)
        turn(0.0, 0.0)
        servos.forEach {
            val positions = org.mockito.ArgumentCaptor.forClass(Double::class.javaObjectType)
            verify(it, times(3)).setPosition(positions.capture())
            val (initial, coasting, stopped) = positions.allValues
            assertTrue(initial < 0.5 && coasting < initial)
            assertEquals(0.5, stopped, 1e-9)
        }
        assertTrue(TurretLead.degrees(-0.9, 0.0) < 0.0)
        assertEquals(0.0, TurretLead.degrees(0.0, Double.NaN), 0.0)
        assertEquals(-20.0, TurretLead.degrees(0.0, 50.0), 0.0)
    }

    @Test fun liveRedSteersWithoutClockSyncOnlyAfterTwoSettledImages() {
        val camera = mock(SnapScriptVision::class.java)
        with(Shot(camera)) {
            control.trackRedHive()
            val target = checkNotNull(HiveAutoAim.upperLip(HiveColor.RED, 1.0)).point
            fun step(time: Long, id: Double, lateral: Double) {
                now = time
                val pose = RobotPose(target.x - 1.024101, target.y - lateral, 0.0)
                val packet = SnapScriptPacket(Vec3(pose.xMeters + .134391, pose.yMeters, .22),
                    pose, 1.0, null, id, false)
                `when`(camera.read()).thenReturn(SnapVisionFrame(packet, receivedMillis = time.toDouble()))
                control.sample(time)
                control.samplePinpointReady(true)
                vision.update(Pose.zero(), time.toDouble(), false)
                control.update(ControlSnapshot(), false, false, 0.0)
                control.write()
                assertEquals(RobotPose(0.0, 0.0, 0.0), vision.fusedFieldPose)
            }
            step(0, 1.0, .22) // Center before any camera correction.
            step(510, 2.0, .22) // Possibly captured during travel.
            step(810, 3.0, -.22)
            step(930, 4.0, .22) // Conflicts with the previous image.
            step(950, 4.0, .22) // Repeated read.
            servos.forEach { verify(it, times(1)).setPosition(org.mockito.Mockito.anyDouble()) }
            step(1050, 5.0, .21)
            servos.forEach {
                verify(it).setPosition(org.mockito.AdditionalMatchers.eq(0.5 - 3.75 / (416.7 * 89 / 90), 1e-9))
            }
        }
    }

    @Test fun visionCorrectionsRampBetweenImagesWithoutDelayingCounterRotation() = with(Shot()) {
        control.trackRedHive()
        fun step(time: Long, degrees: Double, target: Double?) {
            localizer.setPose(Pose(0.0, 0.0, Math.toRadians(degrees)))
            control.sample(time)
            control.samplePinpointReady(true)
            `when`(vision.redBearing).thenReturn(target?.let(Math::toRadians))
            control.update(ControlSnapshot(), false, false, 0.0)
            control.write()
        }
        step(0, 0.0, null)
        step(10, 0.0, 22.0)
        step(20, 0.0, 22.0)
        step(30, 0.0, 22.0)
        step(40, 30.0, -25.5)
        step(50, -100.0, 104.5)
        servos.forEach {
            val positions = org.mockito.ArgumentCaptor.forClass(Double::class.javaObjectType)
            val expected = listOf(0.0, 1.5, 3.0, 4.5, -25.5, 90.0)
            verify(it, times(expected.size)).setPosition(positions.capture())
            for ((position, degrees) in positions.allValues.zip(expected)) {
                assertEquals(degrees, (.5 - position) * 416.7 * 89 / 90, 1e-8)
            }
        }
    }

    @Test fun searchesAfterSettlingThenTracksHiveCenterAcrossHeadingWrap() = with(Shot()) {
        control.trackRedHive()
        fun step(time: Long, heading: Double, ready: Boolean) {
            now = time
            control.sample(time)
            localizer.setPose(Pose(0.0, 0.0, Math.toRadians(heading)))
            control.samplePinpointReady(ready)
            control.update(ControlSnapshot(), false, false, 0.0)
            control.write()
        }
        step(0, 0.0, false)
        servos.forEach { verify(it, never()).setPosition(org.mockito.Mockito.anyDouble()) }
        step(10, 170.0, true)
        step(1000, 170.0, true)
        step(1220, 170.0, true)
        `when`(vision.redCenterBearing).thenReturn(Math.toRadians(1.5))
        step(1230, 170.0, true)
        `when`(vision.redCenterBearing).thenReturn(Math.toRadians(-28.5))
        step(1240, -160.0, true)
        `when`(vision.redCenterBearing).thenReturn(Math.toRadians(-108.5))
        step(1250, -80.0, true)
        val travel = 416.7 * 89.0 / 90.0
        servos.forEach {
            verify(it).position = 0.5
            for (angle in listOf(1.5, -28.5, -90.0)) {
                verify(it).setPosition(org.mockito.AdditionalMatchers.eq(0.5 - angle / travel, 1e-9))
            }
        }
    }

    @Test fun idleCentersOnceAndCancelReleasesUntilTheNextIdleFrame() = with(Shot()) {
        fun idle(cancel: Boolean = false) {
            control.update(ControlSnapshot(a = cancel), false, false, 0.2)
            control.write()
        }
        servos.forEach { verify(it, never()).setPosition(org.mockito.Mockito.anyDouble()) }
        idle()
        idle()
        servos.forEach { verify(it).position = 0.5 }
        verify(vision).pauseLocalization(anyLong())
        clearInvocations(*servos.toTypedArray())
        idle(cancel = true)
        idle(cancel = true)
        servos.forEach { verify(it).setPwmDisable() }
        idle()
        servos.forEach { verify(it).position = 0.5 }
        verify(vision, times(2)).pauseLocalization(anyLong())
    }

    @Test fun cancelReleasesTheTurretAndRequalifiesTheSameTargetDuringATurn() {
        val saved = Calibration.snapshot()
        try {
            Calibration(true, 0.2, 40.0, 20.0, 80.0, 3240.0).apply()
            with(Shot()) {
                update(0)
                control.update(ControlSnapshot(a = true), false, true, 0.2)
                control.write()
                update(50)
                verify(vision, times(2)).pauseLocalization(anyLong())
                val pose = checkNotNull(vision.poseForAim)
                for (ms in 0..100 step 10) {
                    val turning = pose.copy(headingRadians = Math.toRadians(ms * 0.01))
                    `when`(vision.poseForAim).thenReturn(turning)
                    `when`(vision.fusedFieldPose).thenReturn(turning)
                    assertEquals(1.0, update(1100L + ms), 0.0)
                }
            }
        } finally {
            saved.apply()
        }
    }

    @Test fun tipCanRetargetDuringTravelWithoutInterruptingFeed() {
        val saved = Calibration.snapshot()
        try {
            Calibration(true, 0.2, 40.0, 20.0, 80.0, 3240.0).apply()
            with(Shot()) {
                update(0)
                val pose = vision.poseForAim
                `when`(vision.poseForAim).thenReturn(null)
                `when`(vision.localizationPaused).thenReturn(true)
                val packet = checkNotNull(vision.frame.packet)
                `when`(vision.frame).thenReturn(SnapVisionFrame(packet = packet.copy(blueAngle = -1.0)))
                assertEquals(1.0, update(50), 0.0)
                verify(vision, times(2)).pauseLocalization(anyLong())
                assertEquals(1.0, update(1100), 0.0)
                assertEquals(1.0, update(1200), 0.0)
                `when`(vision.poseForAim).thenReturn(pose)
                `when`(vision.localizationPaused).thenReturn(false)
                assertEquals(1.0, update(1201), 0.0)
                assertEquals(1.0, update(1301), 0.0)
                clearInvocations(*servos.toTypedArray())
                `when`(vision.frame).thenReturn(SnapVisionFrame())
                update(1310)
                servos.forEach { verify(it, never()).setPosition(org.mockito.Mockito.anyDouble()) }
                control.update(ControlSnapshot(), false, false, 0.2)
                control.write()
                servos.forEach { verify(it).position = 0.5 }
                verify(vision, times(3)).pauseLocalization(anyLong())
            }
        } finally {
            saved.apply()
        }
    }

    private data class Calibration(
        val camera: Boolean, val flight: Double, val distance: Double,
        val min: Double, val max: Double, val rpm: Double
    ) {
        fun apply() {
            HiveCameraMount.configured = camera
            Tuning.flightSeconds = flight
            Tuning.flightReferenceDistanceInches = distance
            Tuning.minShotDistanceInches = min
            Tuning.maxShotDistanceInches = max
            Tuning.shotCalibrationRpm = rpm
        }

        companion object {
            fun snapshot() = Calibration(
                HiveCameraMount.configured, Tuning.flightSeconds,
                Tuning.flightReferenceDistanceInches, Tuning.minShotDistanceInches,
                Tuning.maxShotDistanceInches, Tuning.shotCalibrationRpm
            )
        }
    }
}
