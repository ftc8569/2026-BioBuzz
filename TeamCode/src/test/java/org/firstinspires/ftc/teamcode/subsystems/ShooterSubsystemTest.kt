package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.hardware.configuration.annotations.MotorType
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType
import org.firstinspires.ftc.teamcode.hardware.BioBuzzShooterMotor
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import org.firstinspires.ftc.teamcode.commands.FeedControls
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.junit.After
import org.junit.Before
import org.junit.Assert.*
import org.junit.Test
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.*

class ShooterSubsystemTest {
    @Before fun useTestModel() = restoreModel()

    @After fun restoreModel() {
        ShooterLqrTuning.kV = ShooterLqrTuning.DEFAULT_KV
        ShooterLqrTuning.kA = ShooterLqrTuning.DEFAULT_KA
        ShooterLqrTuning.rpmTolerance = ShooterLqrTuning.DEFAULT_RPM_TOLERANCE
        ShooterLqrTuning.voltageTolerance = ShooterLqrTuning.DEFAULT_VOLTAGE_TOLERANCE
    }

    private class Rig(val cpr1: Double = 28.0, val cpr2: Double = 28.0, val startBlocker: Boolean = true) {
        val motor1 = mock(DcMotorEx::class.java)
        val motor2 = mock(DcMotorEx::class.java)
        val blocker = mock(ServoImplEx::class.java)
        var speed1 = 0.0
        var speed2 = 0.0
        var power1 = 0.0
        var power2 = 0.0
        var now = 0L
        var voltage = 12.0
        var otherVoltage = Double.NaN
        var voltageReads = 0
        val shooter: ShooterSubsystem

        init {
            val map = mock(HardwareMap::class.java)
            val sensor = mock(VoltageSensor::class.java)
            val otherSensor = mock(VoltageSensor::class.java)
            `when`(sensor.voltage).thenAnswer { voltageReads++; voltage }
            `when`(otherSensor.voltage).thenAnswer { voltageReads++; otherVoltage }
            `when`(map.getAll(VoltageSensor::class.java)).thenReturn(listOf(sensor, otherSensor))
            `when`(map.get(DcMotorEx::class.java, "shooter1")).thenReturn(motor1)
            `when`(map.get(DcMotorEx::class.java, "driveFL")).thenReturn(motor1)
            `when`(map.get(DcMotorEx::class.java, "shooter2")).thenReturn(motor2)
            `when`(map.get(Servo::class.java, "blocker")).thenReturn(blocker)
            for ((motor, cpr) in listOf(motor1 to cpr1, motor2 to cpr2)) {
                val profile = mock(MotorConfigurationType::class.java)
                `when`(profile.ticksPerRev).thenReturn(cpr)
                `when`(motor.motorType).thenReturn(profile)
            }
            `when`(motor1.velocity).thenAnswer { speed1 }
            `when`(motor2.velocity).thenAnswer { speed2 }
            doAnswer { power1 = it.getArgument(0); null }.`when`(motor1).setPower(anyDouble())
            doAnswer { power2 = it.getArgument(0); null }.`when`(motor2).setPower(anyDouble())
            shooter = ShooterSubsystem(map) { now }
            if (startBlocker) {
                shooter.sampleBlockerReference(false)
                shooter.sampleBlockerReference(true)
                shooter.startBlockerControl()
            }
        }

        fun rpm(first: Double, second: Double = first) {
            // Physical shooter-1 encoder counts are independent of the selected Hub profile.
            speed1 = first * 28.0 / 60.0
            speed2 = -second * cpr2 / 60.0
        }

        // Fixed test target: 0.64 * 4500 = 2880 RPM, independent of the operator preset.
        fun step(ms: Long = 0, power: Double = 0.64, mode: ControlMode = ControlMode.VELOCITY_LQR) {
            now += ms * 1_000_000
            // Publish a sample deterministically; production does this on the poller.
            shooter.batteryVoltage.pollOnce()
            shooter.updateShot(power, mode)
        }
    }

    @Test fun `paired shooter motors use opposite software directions`() {
        val rig = Rig()
        verify(rig.motor1).direction = DcMotorSimple.Direction.FORWARD
        verify(rig.motor2).direction = DcMotorSimple.Direction.REVERSE
    }

    @Test fun `constructor and immediate stop leave blocker untouched before Start`() {
        val rig = Rig(startBlocker = false)
        verify(rig.blocker, never()).setPosition(anyDouble())
        rig.shooter.setControlMode(ControlMode.MANUAL_POWER)
        rig.shooter.setFlywheelPower(0.0)
        rig.shooter.forceStop()
        verify(rig.blocker, never()).setPosition(anyDouble())
    }

    @Test fun `phased setup and forced output commits leave blocker untouched before Start`() {
        val rig = Rig(startBlocker = false)
        rig.shooter.enablePhasedIo()
        rig.shooter.commitOutputs(force = true)
        rig.shooter.forceStop()
        verify(rig.blocker, never()).setPosition(anyDouble())
    }

    @Test fun `blocker permission closes the gate even when flywheel readiness is latched`() {
        val rig = Rig()
        rig.shooter.enablePhasedIo()
        rig.rpm(2880.0)
        rig.shooter.beginFrame()
        assertTrue(rig.shooter.updateShot(0.64, ControlMode.VELOCITY_LQR))
        rig.shooter.permitBlocker(false)
        rig.shooter.commitOutputs()
        assertTrue(rig.shooter.feedReady)
        assertFalse(rig.shooter.blockerOpen)
        verify(rig.blocker, never()).setPosition(0.92)
        rig.shooter.permitBlocker(true)
        rig.shooter.commitOutputs()
        verify(rig.blocker).setPosition(0.92)
        rig.shooter.permitBlocker(false)
        rig.now += 150_000_000
        rig.shooter.commitOutputs()
        assertFalse(rig.shooter.blockerOpen)
        verify(rig.blocker, atLeast(2)).setPosition(0.0)
    }

    @Test fun `diagnostic uses the exact RPM and frozen model with the frame battery sample`() {
        val rig = Rig()
        val shooter = rig.shooter
        shooter.enablePhasedIo()
        val rpm = 3240.013
        rig.rpm(rpm)
        val model = readFlywheelLqrConfig()
        shooter.diagnosticModel = model
        rig.voltage = 10.0
        shooter.batteryVoltage.pollOnce()
        shooter.beginFrame(includeDiagnostics = false)

        ShooterLqrTuning.kV *= 2.0
        rig.voltage = Double.NaN
        shooter.batteryVoltage.pollOnce()
        assertTrue(shooter.updateDiagnosticShot(rpm))
        assertEquals(rpm, shooter.targetRpm, 0.0)
        assertEquals(model.kV * rpm, shooter.lqrRequestedVolts, 1e-9)
        assertEquals(model.kV * rpm / 10.0, shooter.flywheelPower1, 1e-9)
        assertEquals(BatteryVoltageMonitor.Sample(10.0, true), shooter.frameBatterySample)
    }

    @Test fun `phased feedback reads only the encoder required by LQR`() {
        val rig = Rig()
        rig.shooter.enablePhasedIo()
        rig.rpm(2880.0, 4000.0)
        clearInvocations(rig.motor1, rig.motor2)

        rig.shooter.beginFrame(readFeedback = true, includeDiagnostics = false)
        assertTrue(rig.shooter.updateShot(0.64, ControlMode.VELOCITY_LQR))
        verify(rig.motor1).velocity
        verifyNoMoreInteractions(rig.motor1)
        verifyNoInteractions(rig.motor2)
        assertEquals(2880.0, rig.shooter.measuredRpm1, 1e-9)
        assertEquals(0.0, rig.shooter.measuredRpm2, 0.0)

        clearInvocations(rig.motor1, rig.motor2)
        rig.shooter.beginFrame(readFeedback = false, includeDiagnostics = true)
        verify(rig.motor1).currentPosition
        verify(rig.motor1).velocity
        verify(rig.motor2).currentPosition
        verify(rig.motor2).velocity
        assertEquals(4000.0, rig.shooter.measuredRpm2, 1e-9)
    }

    @Test fun `phased manual and idle frames skip encoders while still sampling battery voltage`() {
        val rig = Rig()
        rig.shooter.enablePhasedIo()
        rig.voltage = 10.0
        rig.shooter.batteryVoltage.pollOnce()
        clearInvocations(rig.motor1, rig.motor2)

        rig.shooter.beginFrame(readFeedback = false, includeDiagnostics = false)
        rig.shooter.updateShot(0.5, ControlMode.MANUAL_POWER)
        verifyNoInteractions(rig.motor1, rig.motor2)
        assertEquals(0.6, rig.shooter.flywheelPower1, 1e-9)

        rig.now += 3_000_000_000L
        rig.shooter.beginFrame(readFeedback = false, includeDiagnostics = false)
        rig.shooter.updateShot(0.5, ControlMode.MANUAL_POWER)
        assertFalse(rig.shooter.feedReady)
        rig.shooter.setFlywheelPower(0.0)
        assertFalse(rig.shooter.feedReady)
        verifyNoInteractions(rig.motor1, rig.motor2)
    }

    @Test fun `100 Hz LQR ticks use fresh feedback without repeated mode or telemetry reads`() {
        val rig = Rig()
        clearInvocations(rig.motor1, rig.motor2, rig.blocker)
        val oracle = FlywheelLqr()
        repeat(100) { index ->
            val rpm = 2700.0 + index
            rig.rpm(rpm, 0.0)
            rig.step(10)
            val dt = if (index == 0) 0.020 else 0.010
            val expected = (oracle.calculate(rpm, 2880.0, dt, readFlywheelLqrConfig())!!/12.0).coerceIn(0.0,1.0)
            assertEquals(expected, rig.power1, 1e-9)
            assertEquals(expected, rig.power2, 1e-9)
            assertEquals(rpm, rig.shooter.measuredRpm1, 1e-9)
            assertEquals(expected, rig.shooter.flywheelPower1, 1e-9)
            assertEquals(expected, rig.shooter.flywheelPower2, 1e-9)
            assertEquals(0.0, rig.shooter.blockerCommandedPosition, 0.0)
            if (index > 0) assertEquals(100.0, rig.shooter.lqrFrequencyHz, 1e-9)
        }
        for (motor in listOf(rig.motor1, rig.motor2)) {
            verify(motor, times(100)).velocity
            verify(motor, times(100)).currentPosition
            verify(motor, never()).setMode(any(DcMotor.RunMode::class.java))
            verify(motor, never()).power
        }
        verify(rig.blocker, never()).position
        rig.shooter.setFlywheelPower(0.0)
        assertEquals(0.0, rig.shooter.lqrFrequencyHz, 0.0)
        assertEquals(0.0, rig.shooter.flywheelPower1, 0.0)
    }

    @Test fun `control loops never read voltage sensors`() {
        val rig = Rig()
        repeat(10) {
            rig.shooter.updateShot(0.5, ControlMode.MANUAL_POWER)
            rig.shooter.setFlywheelPower(-0.5)
            rig.shooter.setFlywheelPower(0.0)
        }
        assertEquals(0, rig.voltageReads)
    }

    @Test fun `control uses latest published voltage without polling`() {
        val rig = Rig()
        rig.voltage = 10.0
        rig.shooter.batteryVoltage.pollOnce()
        val reads = rig.voltageReads
        rig.voltage = 14.0
        rig.shooter.updateShot(0.5, ControlMode.MANUAL_POWER)
        assertEquals(0.6, rig.power1, 1e-9)
        assertEquals(reads, rig.voltageReads)
        rig.shooter.batteryVoltage.pollOnce()
        rig.shooter.updateShot(0.5, ControlMode.MANUAL_POWER)
        assertEquals(0.5 * 12.0 / 14.0, rig.power1, 1e-9)
    }

    @Test fun `profiling captures shooter hardware reads without adding voltage reads`() {
        val rig = Rig()
        var clock = 0L
        val profiler = LoopProfiler { clock }
        rig.shooter.loopProfiler = profiler
        `when`(rig.motor1.currentPosition).thenAnswer { clock += 3_000_000; 0 }
        rig.shooter.updateShot(0.5, ControlMode.MANUAL_POWER)
        assertEquals(0.5, rig.power1, 0.0)
        assertEquals(0, rig.voltageReads)
        // The worker uses the same profiler, with an explicitly separate background stage.
        rig.shooter.batteryVoltage.pollOnce()
        clock = 1_000_000_000
        val samples = profiler.snapshotIfDue()!!.associateBy { it.stage }
        assertEquals(3.0, samples.getValue(LoopStage.SHOOTER_ENCODERS).maxMs, 0.0)
        for (stage in listOf(LoopStage.SHOOTER_OUTPUT,
                LoopStage.BLOCKER_OUTPUT, LoopStage.VOLTAGE_POLL)) {
            assertTrue(samples.getValue(stage).calls > 0)
        }
    }

    @Test fun `rebuilt flywheel feedforward takes more duty at lower voltage`() {
        val rig = Rig()
        rig.rpm(1500.0)
        for (voltage in listOf(12.0, 10.0, 7.0)) {
            rig.voltage = voltage
            rig.step(power = 1500.0 / 4500.0)
            assertEquals((7.30 / voltage).coerceAtMost(1.0), rig.power1, 1e-9)
            assertEquals(rig.power1, rig.power2, 0.0)
        }
    }

    @Test fun `LQR equilibrium voltage tracks battery voltage without changing RPM target`() {
        val rig = Rig()
        rig.rpm(2880.0)
        for (voltage in listOf(12.0, 10.0, 14.0)) {
            rig.voltage = voltage
            rig.step(20)
            assertEquals(ShooterLqrTuning.kV * 2880.0 / voltage, rig.power1, 1e-9)
            assertEquals(rig.power1, rig.power2, 0.0)
            assertEquals(2880.0, rig.shooter.targetRpm, 1e-9)
        }
    }

    @Test fun `manual and reverse power are normalized and saturated`() {
        val rig = Rig()
        rig.voltage = 10.0
        rig.step(power = 0.5, mode = ControlMode.MANUAL_POWER)
        assertEquals(0.6, rig.power1, 1e-9)
        assertEquals(0.6, rig.power2, 1e-9)
        rig.shooter.setFlywheelPower(-0.5)
        assertEquals(-0.6, rig.power1, 1e-9)
        assertEquals(-0.6, rig.power2, 1e-9)
        rig.step(power = 1.0, mode = ControlMode.MANUAL_POWER)
        assertEquals(1.0, rig.power1, 0.0)
        rig.shooter.setFlywheelPower(-1.0)
        assertEquals(-1.0, rig.power1, 0.0)
        rig.shooter.setFlywheelPower(0.0)
        assertEquals(0.0, rig.power1, 0.0)
    }

    @Test fun `lowest valid sensor is used and invalid readings fall back to nominal`() {
        val rig = Rig()
        rig.voltage = 14.0
        rig.otherVoltage = 10.0
        rig.step(power = 0.5, mode = ControlMode.MANUAL_POWER)
        assertEquals(0.6, rig.power1, 1e-9)
        for (invalid in listOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            rig.voltage = invalid
            rig.otherVoltage = invalid
            rig.step(power = 0.5, mode = ControlMode.MANUAL_POWER)
            assertEquals(0.5, rig.power1, 0.0)
            assertEquals(0.5, rig.power2, 0.0)
        }
    }

    @Test fun `one to one profile converts both readings to actual RPM`() {
        val profile = BioBuzzShooterMotor::class.java.getAnnotation(MotorType::class.java)!!
        assertEquals(28.0, profile.ticksPerRev, 0.0)
        assertEquals(1.0, profile.gearing, 0.0)
        val rig = Rig(profile.ticksPerRev, profile.ticksPerRev)
        rig.speed1 = 50.0 * 2786.0 / 60.0
        rig.speed2 = -rig.speed1
        rig.step()
        assertEquals(4975.0, rig.shooter.measuredRpm1, 1e-9)
        assertEquals(4975.0, rig.shooter.measuredRpm2, 1e-9)
        assertEquals(2880.0, rig.shooter.targetRpm, 1e-9)
        assertEquals(1344.0, rig.shooter.targetTicksPerSecond1, 1e-9)
    }

    @Test fun `geared hub profile does not scale down one to one shooter feedback`() {
        val rig = Rig(2786.0, 2786.0)
        rig.speed1 = 1512.0 // 3240 RPM on the installed 28-count encoder.
        rig.speed2 = Double.NaN // Diagnostic only; cannot affect control or readiness.
        rig.step(power = 0.72)
        assertEquals(3240.0, rig.shooter.measuredRpm1, 1e-9)
        assertEquals(1512.0, rig.shooter.targetTicksPerSecond1, 1e-9)
        assertTrue(rig.shooter.atSpeed)
        assertTrue(rig.shooter.feedReady)
        assertEquals(ShooterLqrTuning.kV * 3240.0 / 12.0, rig.power1, 1e-9)
        assertEquals(rig.power1, rig.power2, 0.0)
    }

    @Test fun `Panels model changes affect shared LQR output on next loop`() {
        val rig = Rig()
        rig.rpm(2880.0)
        rig.step()
        val previous = rig.power1
        ShooterLqrTuning::class.java.getField("kV").setDouble(null, ShooterLqrTuning.kV * 1.1)
        rig.step(20)
        assertEquals(previous * 1.1, rig.power1, 1e-9)
        assertEquals(rig.power1, rig.power2, 0.0)
        verify(rig.motor1).setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER)
    }

    @Test fun `unchanged Panels settings reuse their model while live edits replace it`() {
        val initial = readFlywheelLqrConfig()
        assertSame(initial, readFlywheelLqrConfig(initial))
        ShooterLqrTuning.kV = Double.NaN
        val edited = readFlywheelLqrConfig(initial)
        assertTrue(edited.kV.isNaN())
        assertNotSame(initial, edited)
        assertSame(edited, readFlywheelLqrConfig(edited))
    }

    @Test fun `invalid LQR model stops output and closes latched feeding`() {
        val rig = Rig()
        rig.rpm(2880.0)
        rig.step()
        assertTrue(rig.shooter.feedReady)
        ShooterLqrTuning.kA = 0.0
        rig.step(20)
        assertEquals(0.0, rig.power1, 0.0)
        assertEquals(0.0, rig.power2, 0.0)
        assertFalse(rig.shooter.feedReady)
        assertFalse(rig.shooter.blockerOpen)
        assertTrue(rig.shooter.speedStatus.startsWith("LQR disabled"))
    }

    @Test fun `transfer latches after RPM one reaches one percent and survives speed drops`() {
        val rig = Rig(60.0, 60.0)
        rig.rpm(2735.0, 2880.0)
        rig.step()
        assertFalse(rig.shooter.feedReady)
        rig.rpm(3025.0, 2880.0)
        rig.step(20)
        assertFalse(rig.shooter.feedReady)
        rig.rpm(2852.0, 0.0) // Flywheel 2 is ignored; RPM 1 is just inside -1%.
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
        assertTrue(rig.shooter.blockerOpen)
        rig.rpm(2908.0, 6000.0) // RPM 1 just inside +1%.
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
        rig.rpm(2735.0, 2880.0)
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
        assertTrue(rig.shooter.blockerOpen)
        assertFalse(rig.shooter.atSpeed)
        assertEquals(0.64, FeedControls.intakePower(false, 0.0, 0.64, 0.64,
            rig.shooter.feedReady), 0.0)
        assertEquals(0.0, FeedControls.intakePower(true, 0.0, 0.64, 0.64,
            rig.shooter.feedReady), 0.0)
        rig.rpm(3025.0, 2880.0)
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
        rig.rpm(2880.0, 2880.0)
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
    }

    @Test fun `release reverse and mode changes reset the feed latch`() {
        val rig = Rig()
        rig.rpm(2880.0)
        rig.step()
        assertTrue(rig.shooter.feedReady)
        rig.shooter.setFlywheelPower(0.0)
        assertFalse(rig.shooter.feedReady)
        assertFalse(rig.shooter.blockerOpen)
        rig.rpm(2000.0)
        rig.step(20)
        assertFalse(rig.shooter.feedReady)
        rig.rpm(2880.0)
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
        rig.shooter.setFlywheelPower(-0.8)
        assertFalse(rig.shooter.feedReady)
        rig.rpm(2880.0)
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
        rig.shooter.setControlMode(ControlMode.MANUAL_POWER)
        assertFalse(rig.shooter.feedReady)
        rig.shooter.setControlMode(ControlMode.VELOCITY_LQR)
        rig.rpm(2000.0)
        rig.step(20)
        assertFalse(rig.shooter.feedReady)
    }

    @Test fun `each motor uses its own encoder counts and a preset change resets readiness`() {
        val rig = Rig(28.0, 56.0)
        rig.rpm(2880.0)
        rig.step()
        assertEquals(2880.0, rig.shooter.measuredRpm1, 1e-9)
        assertEquals(2880.0, rig.shooter.measuredRpm2, 1e-9)
        assertTrue(rig.shooter.feedReady)
        rig.step(20, power = 0.8)
        assertEquals(3600.0, rig.shooter.targetRpm, 0.0)
        assertFalse(rig.shooter.feedReady)
    }

    @Test fun `zero RPM never triggers a timed motor shutdown`() {
        val rig = Rig()
        rig.step()
        rig.step(10000)
        assertTrue(rig.power1 > 0.0)
        assertEquals(rig.power1, rig.power2, 0.0)
        assertFalse(rig.shooter.feedReady)
        rig.rpm(2880.0, 0.0)
        rig.step(20)
        assertTrue(rig.shooter.feedReady)
        rig.rpm(0.0, 2880.0)
        rig.step(20)
        assertTrue(rig.power1 > 0.0)
        assertTrue(rig.shooter.feedReady)
    }

    @Test fun `both motors use RPM one even when RPM two disagrees`() {
        val rig = Rig()
        rig.rpm(2800.0, 6000.0)
        rig.step()
        val first = rig.power1
        assertEquals(first, rig.power2, 0.0)
        rig.speed2 = Double.NaN
        rig.step(20)
        assertEquals(first, rig.power1, 1e-9)
        assertEquals(first, rig.power2, 1e-9)
    }

    @Test fun `invalid LQR weights keep both motors off while the button remains held`() {
        val rig = Rig()
        rig.step()
        ShooterLqrTuning.rpmTolerance = 0.0
        rig.step(20)
        rig.step(3000)
        assertEquals(0.0, rig.power1, 0.0)
        assertEquals(0.0, rig.power2, 0.0)
        assertFalse(rig.shooter.feedReady)
    }

    @Test fun `manual mode runs raw power and switching or releasing closes feeding`() {
        val rig = Rig()
        rig.step(mode = ControlMode.MANUAL_POWER)
        assertEquals(0.64, rig.power1, 0.0)
        assertFalse(rig.shooter.blockerOpen)
        rig.rpm(2880.0)
        rig.step(20, mode = ControlMode.MANUAL_POWER)
        assertTrue(rig.shooter.blockerOpen)
        rig.rpm(0.0)
        rig.step(20, mode = ControlMode.VELOCITY_LQR)
        assertFalse(rig.shooter.blockerOpen)
        rig.shooter.setFlywheelPower(0.0)
        assertEquals(0.0, rig.power1, 0.0)
        assertEquals(0.0, rig.power2, 0.0)
        assertEquals(0.0, rig.shooter.targetRpm, 0.0)
        rig.shooter.setFlywheelPower(-0.8)
        assertEquals(-0.8, rig.power1, 0.0)
        assertFalse(rig.shooter.feedReady)
    }

    @Test fun `invalid numeric input never produces NaN motor power`() {
        ShooterLqrTuning.kV = Double.NaN
        val rig = Rig()
        rig.step()
        assertEquals(0.0, rig.power1, 0.0)
        assertFalse(rig.shooter.feedReady)
        restoreModel()
        val badProfile = Rig(0.0, 28.0)
        badProfile.step()
        assertEquals(0.0, badProfile.power1, 0.0)
        assertFalse(badProfile.shooter.feedReady)
    }
    @Test fun `invalid flywheel one feedback closes previously latched feeding`() {
        val rig = Rig()
        rig.rpm(2880.0)
        rig.step()
        assertTrue(rig.shooter.feedReady)
        rig.speed1 = Double.NaN
        rig.step(20)
        assertEquals(0.0, rig.power1, 0.0)
        assertFalse(rig.shooter.feedReady)
        assertFalse(rig.shooter.blockerOpen)
    }

    @Test fun `legacy PID mode name delegates to LQR for old autonomous callers`() {
        val rig = Rig()
        rig.rpm(2880.0)
        rig.shooter.updateShot(0.64, ControlMode.VELOCITY_PID)
        assertEquals(ControlMode.VELOCITY_LQR, rig.shooter.controlMode)
        assertEquals(ShooterLqrTuning.kV * 2880.0 / 12.0, rig.power1, 1e-9)
    }

    @Test fun `LQR uses observed interval and resets to nominal interval after release`() {
        val rig = Rig()
        rig.rpm(2800.0)
        rig.step(20)
        rig.step(66)
        val oracle = FlywheelLqr()
        oracle.calculate(2800.0, 2880.0, 0.066, readFlywheelLqrConfig())
        assertEquals(oracle.feedbackGain, rig.shooter.lqrFeedbackGain, 1e-12)
        rig.shooter.setFlywheelPower(0.0)
        rig.step(5000)
        oracle.calculate(2800.0, 2880.0, 0.020, readFlywheelLqrConfig())
        assertEquals(oracle.feedbackGain, rig.shooter.lqrFeedbackGain, 1e-12)
    }

}
