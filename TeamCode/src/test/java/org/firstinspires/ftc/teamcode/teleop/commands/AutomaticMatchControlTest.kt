package org.firstinspires.ftc.teamcode.teleop.commands

import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorController
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.pedro.SnapshotLocalizer
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim
import org.firstinspires.ftc.teamcode.teleop.vision.HiveColor
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.vision.HiveCameraMount
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapScriptPacket
import org.firstinspires.ftc.teamcode.vision.SnapVisionFrame
import org.firstinspires.ftc.teamcode.vision.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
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
        val collect = ControlSnapshot(right_trigger = 1f)
        val shoot = collect.copy(right_bumper = true)
        assertEquals(0.0, control.update(collect, ControlSnapshot(), false, 3240.0, false, 0.2, blockerClosed = true), 0.0)
        assertEquals(1.0, control.update(shoot, ControlSnapshot(), true, 3240.0, false, 0.2, blockerClosed = true), 0.0)
        assertFalse(control.feed)
    }

    private class Shot {
        val beams: List<DigitalChannel>
        val vision: TeleOpVision
        val control: AutomaticMatchControl
        private val pollen: PollenSensors
        private var now = 0L
        private val shoot = ControlSnapshot(right_bumper = true)

        init {
            val hardware = mock(HardwareMap::class.java)
            val pinpoint = mock(GoBildaPinpointDriver::class.java)
            `when`(pinpoint.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.READY)
            `when`(hardware.get(GoBildaPinpointDriver::class.java, "pinpoint")).thenReturn(pinpoint)
            for (name in listOf("turretLeft", "turretRight")) {
                `when`(hardware.tryGet(CRServo::class.java, name)).thenReturn(mock(CRServo::class.java))
            }
            val intake = mock(DcMotorEx::class.java)
            `when`(intake.controller).thenReturn(mock(DcMotorController::class.java))
            `when`(hardware.tryGet(DcMotorEx::class.java, "intake1")).thenReturn(intake)
            for (index in 1..3) {
                val beam = mock(DigitalChannel::class.java)
                `when`(beam.state).thenReturn(index != 1)
                `when`(hardware.tryGet(DigitalChannel::class.java, "pollen$index")).thenReturn(beam)
            }
            beams = (1..3).map { hardware.tryGet(DigitalChannel::class.java, "pollen$it")!! }
            val tip = 0.3
            val cell = checkNotNull(HiveAutoAim.upperCell(HiveColor.BLUE, tip)).point
            val pose = RobotPose(cell.x - 1.0, cell.y, 0.0)
            vision = mock(TeleOpVision::class.java)
            `when`(vision.frame).thenReturn(SnapVisionFrame(
                packet = SnapScriptPacket(Vec3(0.0, 0.0, 0.0), pose, null, tip, 1.0, false)
            ))
            `when`(vision.fusedFieldPose).thenReturn(pose)
            `when`(vision.poseForAim).thenReturn(pose)

            val localizer = SnapshotLocalizer()
            localizer.capture(MotionState.ofVelocity(Pose.zero(), Velocity(0.0, 2.0, 0.0)))
            pollen = PollenSensors(hardware)
            control = AutomaticMatchControl(hardware, localizer, vision, pollen) { now }
            sample(0)
            control.update(ControlSnapshot(), ControlSnapshot(x = true), false, 0.0, false, 0.2, blockerClosed = true)
        }

        private fun sample(time: Long) {
            now = time
            pollen.sample(time)
            clearInvocations(*beams.toTypedArray())
            control.sample(time)
            control.samplePinpointReady()
            beams.forEach { verify(it, never()).state }
        }

        fun update(time: Long, rpm: Double = 3240.0, closed: Boolean = true): Double {
            sample(time)
            return control.update(shoot, ControlSnapshot(), true, rpm, true, 0.2, closed)
        }
    }

    private fun withFirstPulse(test: Shot.() -> Unit) {
        val saved = Calibration.snapshot()
        try {
            Calibration(true, 360.0, 0.2, 40.0, 20.0, 80.0, 3240.0).apply()
            with(Shot()) {
                assertEquals(0.0, update(50), 0.0)
                assertEquals(1.0, update(150), 0.0)
                assertTrue(control.feed)
                control.recordRollerCommit(1.0)
                test()
            }
        } finally {
            saved.apply()
        }
    }

    @Test fun failedHubReadStopsFeedAndRequalifiesOnFreshFeedback() = withFirstPulse {
        control.holdFeedback(160)
        assertEquals(0.0, control.update(ControlSnapshot(right_bumper = true), ControlSnapshot(), true,
            3240.0, true, 0.2, blockerClosed = true), 0.0)
        assertFalse(control.feed)
        assertEquals(0.0, update(170), 0.0)
        assertEquals(1.0, update(270), 0.0)
        assertTrue(control.feed)
    }

    @Test fun movingFeedRequiresTheCalibratedPresetAndDropsOnVisionLoss() = withFirstPulse {
        assertEquals(0.0, update(205), 0.0)
        assertFalse(control.feed)
        assertEquals(0.0, update(206, 3262.5), 0.0)
        assertFalse(control.feed)
        assertEquals(0.0, update(207), 0.0)
        assertEquals(1.0, update(307), 0.0)
        `when`(vision.poseForAim).thenReturn(null)
        assertEquals(0.0, update(308), 0.0)
        assertFalse(control.feed)
    }

    @Test fun nextPulseRequiresACommittedCloseAndFreshDwell() = withFirstPulse {
        assertEquals(0.0, update(200, closed = false), 0.0)
        assertEquals(0.0, update(201, closed = false), 0.0)
        assertEquals(0.0, update(500, closed = false), 0.0)
        assertEquals(0.0, update(501), 0.0)
        assertEquals(1.0, update(601), 0.0)
    }

    @Test fun pollenGraceBridgesOnlyTheCurrentPulse() = withFirstPulse {
        `when`(beams.first().state).thenReturn(true)
        assertEquals(1.0, update(151, closed = false), 0.0)
        assertEquals(1.0, update(195, closed = false), 0.0)
        assertEquals(0.0, update(200), 0.0)
        assertEquals(0.0, update(201), 0.0)
        assertEquals(0.0, update(301), 0.0)
        assertFalse(control.feed)
    }

    private data class Calibration(
        val camera: Boolean, val ticks: Double, val flight: Double, val distance: Double,
        val min: Double, val max: Double, val rpm: Double
    ) {
        fun apply() {
            HiveCameraMount.configured = camera
            Tuning.turretTicksPerTurn = ticks
            Tuning.flightSeconds = flight
            Tuning.flightReferenceDistanceInches = distance
            Tuning.minShotDistanceInches = min
            Tuning.maxShotDistanceInches = max
            Tuning.shotCalibrationRpm = rpm
        }

        companion object {
            fun snapshot() = Calibration(
                HiveCameraMount.configured, Tuning.turretTicksPerTurn, Tuning.flightSeconds,
                Tuning.flightReferenceDistanceInches, Tuning.minShotDistanceInches,
                Tuning.maxShotDistanceInches, Tuning.shotCalibrationRpm
            )
        }
    }
}
