package org.firstinspires.ftc.teamcode.teleop

import org.firstinspires.ftc.teamcode.teleop.controls.ShooterControls
import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorController
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType
import dev.nextftc.core.commands.CommandManager
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpAutoDog
import org.mockito.Mockito.*

/** Use real subsystems, commands and frame hooks against local hardware doubles. */
internal class TeleOpTestRig(
    private val camera: SnapScriptVision? = null,
    private val autoDog: TeleOpAutoDog? = null,
    nanoTime: () -> Long = { 0L },
    private val runFrameworkLoop: Boolean = false,
    private val useMatchDefault: Boolean = false,
    private val showDetails: Boolean = !useMatchDefault,
    private val shooterControls: ShooterControls = ShooterControls()
) {
    val profiler = LoopProfiler(nanoTime)
    var displayNanos = 0L
    private val refresh = TelemetryRefresh { displayNanos }
    val op = if (runFrameworkLoop) {
        mock(BioBuzzTeleOp::class.java, withSettings().useConstructor(profiler, refresh, showDetails, nanoTime).defaultAnswer(CALLS_REAL_METHODS))
    } else {
        BioBuzzTeleOp(profiler, refresh, showDetails, nanoTime)
    }
    val hardware = mock(HardwareMap::class.java)
    val telemetry = mock(Telemetry::class.java)
    val motors = listOf("driveFL", "driveFR", "driveBL", "driveBR", "shooter1", "shooter2", "intake1", "intake2").map { name ->
        mock(DcMotorEx::class.java).also { motor ->
            `when`(hardware.get(DcMotor::class.java, name)).thenReturn(motor)
            `when`(hardware.get(DcMotorEx::class.java, name)).thenReturn(motor)
            val type = mock(MotorConfigurationType::class.java)
            `when`(type.ticksPerRev).thenReturn(28.0)
            `when`(motor.motorType).thenReturn(type)
            val controller = mock(DcMotorController::class.java)
            `when`(controller.connectionInfo).thenReturn("USB module 1")
            `when`(motor.controller).thenReturn(controller)
        }
    }
    val servo = mock(ServoImplEx::class.java)
    val hub = mock(LynxModule::class.java)
    val packet = mock(LynxModule.BulkData::class.java)
    val physical = mock(Localizer::class.java)
    var pose: Pose = Pose.zero()

    init {
        `when`(hardware.get(Servo::class.java, "blocker")).thenReturn(servo)
        `when`(hardware.getAll(VoltageSensor::class.java)).thenReturn(emptyList())
        `when`(hardware.getAll(LynxModule::class.java)).thenReturn(listOf(hub))
        `when`(physical.state()).thenAnswer { MotionState.ofVelocity(pose, Velocity.zero()) }
        `when`(hub.bulkData).thenReturn(packet)
        `when`(hub.connectionInfo).thenReturn("USB module 1")
        `when`(hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.AUTO)
        op.hardwareMap = hardware
        op.telemetry = telemetry
        op.gamepad1 = Gamepad()
        op.gamepad2 = Gamepad()
    }

    fun configure() {
        if (useMatchDefault) {
            val pinpoint = mock(GoBildaPinpointDriver::class.java)
            `when`(pinpoint.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.READY)
            `when`(hardware.get(GoBildaPinpointDriver::class.java, "pinpoint")).thenReturn(pinpoint)
            op.configureRobot({ physical }, { camera }, findBallCamera = { autoDog }, shooterControls = shooterControls)
        } else {
            op.configureRobot({ physical }, { camera }, automaticMode = false, findBallCamera = { autoDog }, shooterControls = shooterControls)
        }
    }

    fun referenceBlocker() {
        op.onWaitForStart()
        op.gamepad2.y = true
        op.onWaitForStart()
        op.gamepad2.y = false
        clearInvocations(telemetry)
    }

    fun start() {
        configure()
        referenceBlocker()
        op.onStartButtonPressed()
        clearHardware()
    }

    fun runLoops(vararg frames: () -> Unit) {
        check(runFrameworkLoop)
        doAnswer { configure(); referenceBlocker(); null }.`when`(op).onInit()
        doReturn(false).`when`(op).opModeInInit()
        doReturn(false).`when`(op).isStopRequested
        val remaining = frames.iterator()
        doAnswer {
            if (!remaining.hasNext()) return@doAnswer false
            remaining.next()()
            true
        }.`when`(op).opModeIsActive()
        op.runOpMode()
    }

    fun read() = op.beginFrame()
    fun compute() = CommandManager.run()
    fun commit() = op.onUpdate()
    fun frame() { read(); compute(); commit() }
    fun clearHardware() = clearInvocations(*motors.toTypedArray(), servo, physical, hub)
    fun verifyNoHardware() = verifyNoInteractions(*motors.toTypedArray(), servo, physical, hub)
}
