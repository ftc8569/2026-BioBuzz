package org.firstinspires.ftc.teamcode.sim

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorController
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType
import org.firstinspires.ftc.robotcore.external.Func
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit
import org.mockito.Mockito.RETURNS_DEFAULTS
import org.mockito.Mockito.mock
import org.mockito.Mockito.withSettings
import org.mockito.invocation.InvocationOnMock

/** A device whose methods are answered by name; anything not listed returns its type's default. */
internal inline fun <reified T> device(crossinline answer: (InvocationOnMock) -> Any?): T =
    mock(T::class.java, withSettings().stubOnly().defaultAnswer {
        val value = answer(it)
        if (value === Unlisted) RETURNS_DEFAULTS.answer(it) else value
    })

internal object Unlisted

/**
 * Optional and missing hardware on the simulated robot.
 * [missing] names devices that the configuration does not have: asking for one fails as it does on the robot.
 * [ballCamera] adds the webcam "cam". [beams] reads the hopper as filled from slot one.
 */
data class SimRobotConfig(val missing: Set<String> = emptySet(), val ballCamera: Boolean = false, val beams: Boolean = true)

/** Sideswipe wiring connected to a [SimWorld]. The turret turns with [SimParams.turretTurns]. */
class SimHardware(private val world: SimWorld, private val config: SimRobotConfig = SimRobotConfig()) {
    /** The largest power ever written to each motor, so that a motor that moved and came back to 0 shows. */
    val peakPower = world.motors.keys.associateWith { 0.0 }.toMutableMap()
    /** How many times the blocker servo was told to move. */
    var blockerWrites = 0; private set

    private val packet: LynxModule.BulkData = device { Unlisted }
    private val hub: LynxModule = device {
        when (it.method.name) {
            "getConnectionInfo" -> "simulated hub"
            "getBulkData" -> packet
            "getBulkCachingMode" -> LynxModule.BulkCachingMode.OFF
            else -> Unlisted
        }
    }
    private val controller: DcMotorController = device {
        if (it.method.name == "getConnectionInfo") "simulated hub" else Unlisted
    }
    private val shooterType: MotorConfigurationType = device {
        when (it.method.name) {
            "getTicksPerRev" -> SimWorld.TICKS_PER_REV
            "getAchieveableMaxTicksPerSecond" -> 2800.0
            else -> Unlisted
        }
    }

    private fun motor(m: SimMotor): DcMotorEx = device {
        val shooter = m.name == "driveFL" || m.name == "shooter2"
        when (it.method.name) {
            "setPower" -> {
                m.power = it.getArgument(0)
                peakPower[m.name] = maxOf(peakPower.getValue(m.name), Math.abs(m.power))
                null
            }
            "getPower" -> m.power
            "setDirection" -> { m.reversed = it.getArgument<Any>(0) == DcMotorSimple.Direction.REVERSE; null }
            "getDirection" -> if (m.reversed) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            "setMode" -> {
                // The physics apply power directly, which is only right without the hub's own speed control.
                check(it.getArgument<Any>(0) == DcMotor.RunMode.RUN_WITHOUT_ENCODER) { "${m.name}: mode ${it.getArgument<Any>(0)} is not simulated" }
                null
            }
            "getMode" -> DcMotor.RunMode.RUN_WITHOUT_ENCODER
            "setZeroPowerBehavior" -> { m.zeroPower = it.getArgument(0); null }
            "getZeroPowerBehavior" -> m.zeroPower
            "getVelocity" -> if (shooter) world.shooterTicksPerSecond else 0.0
            "getCurrentPosition" -> if (shooter) world.shooterPosition else 0
            "getMotorType" -> shooterType
            "getController" -> controller
            else -> Unlisted
        }
    }

    private val motors = world.motors.mapValues { motor(it.value) }
    private fun turretServo(name: String): ServoImplEx = device {
        when (it.method.name) {
            "setPosition" -> {
                val position = it.getArgument<Double>(0)
                turretServos[name] = position
                // Both servos drive one ring: they must agree.
                if (turretServos.size == 2 && turretServos.values.distinct().size == 1) world.turretCommand = position
                null
            }
            "setPwmDisable" -> { turretServos.remove(name); world.turretCommand = null; null }
            else -> Unlisted
        }
    }
    private val turretServos = mutableMapOf<String, Double>()
    private val turretLeft = turretServo("turretLeft")
    private val turretRight = turretServo("turretRight")
    /** Last position written to the hood, null while it has no PWM. */
    var hoodCommand: Double? = null; private set
    private val hood: ServoImplEx = device {
        when (it.method.name) {
            "setPosition" -> { hoodCommand = it.getArgument(0); world.hoodCommand = hoodCommand; null }
            "setPwmDisable" -> { hoodCommand = null; null }
            else -> Unlisted
        }
    }
    private val beams = (1..4).associate { slot ->
        "pollen$slot" to device<DigitalChannel> {
            if (it.method.name == "getState") world.hopper < slot else Unlisted
        }
    }
    private val blocker: ServoImplEx = device {
        when (it.method.name) {
            "setPosition" -> { blockerWrites++; world.blockerCommand = it.getArgument(0); null }
            "getPosition" -> world.blockerCommand ?: 0.0
            else -> Unlisted
        }
    }

    private fun flowerServo(name: String): ServoImplEx = device {
        when (it.method.name) {
            "setPosition" -> { world.flowerServos[name] = it.getArgument(0); null }
            "getPosition" -> world.flowerServos[name] ?: 0.0
            else -> Unlisted
        }
    }
    private val flowerServos = listOf("flowerLeft", "flowerRight").associateWith(::flowerServo)

    /**
     * BatteryVoltageMonitor polls from its own thread on the wall clock. It gets the value of the
     * last simulated poll ([pollBattery]), so that a run does not depend on that thread's timing.
     */
    @Volatile private var polledVolts = world.volts
    private val battery: VoltageSensor = device { if (it.method.name == "getVoltage") polledVolts else Unlisted }
    fun pollBattery() { polledVolts = world.volts }

    /** The Pinpoint of this robot: its heading rises on a counterclockwise turn (Constants.PINPOINT_HEADING_DIRECTION). */
    private var reading = PinpointReading(SimPose(0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
    private class PinpointReading(val pose: SimPose, val vx: Double, val vy: Double, val omega: Double)

    private fun readPinpoint() {
        val p = world.odometry
        // Velocities are in the frame of the position, as the driver gives them.
        val c = Math.cos(p.h); val s = Math.sin(p.h)
        reading = PinpointReading(SimPose(-p.y, p.x, wrapRadians(p.h)),
            -s * world.vx - c * world.vy, c * world.vx - s * world.vy, world.omega)
    }

    private val pinpoint: GoBildaPinpointDriver = device {
        fun inches(v: Double) = it.getArgument<DistanceUnit>(0).fromInches(v)
        when (it.method.name) {
            "getDeviceStatus" -> GoBildaPinpointDriver.DeviceStatus.READY
            "update" -> { readPinpoint(); null }
            "resetPosAndIMU" -> { world.setOdometry(SimPose(0.0, 0.0, 0.0)); null }
            "setPosition" -> {
                val p = it.getArgument<Pose2D>(0)
                world.setOdometry(SimPose(p.getY(DistanceUnit.INCH), -p.getX(DistanceUnit.INCH), p.getHeading(AngleUnit.RADIANS)))
                null
            }
            "getPosX" -> inches(reading.pose.x)
            "getPosY" -> inches(reading.pose.y)
            "getHeading" -> it.getArgument<Any>(0).let { unit ->
                if (unit is AngleUnit) unit.fromRadians(reading.pose.h) else (unit as UnnormalizedAngleUnit).fromRadians(reading.pose.h) }
            "getVelX" -> inches(reading.vx)
            "getVelY" -> inches(reading.vy)
            "getHeadingVelocity" -> it.getArgument<UnnormalizedAngleUnit>(0).fromRadians(reading.omega)
            else -> Unlisted
        }
    }

    private val webcam: WebcamName = device { Unlisted }

    private fun find(type: Class<*>, name: String): Any? {
        if (name in config.missing) return null
        val found: Any? = motors[name] ?: when (name) {
            "blocker" -> blocker
            "pinpoint" -> pinpoint
            "cam" -> if (config.ballCamera) webcam else null
            "turretLeft" -> turretLeft
            "turretRight" -> turretRight
            "hood" -> hood
            "flowerLeft", "flowerRight" -> flowerServos[name]
            else -> if (config.beams) beams[name] else null
        }
        return found?.takeIf(type::isInstance)
    }

    val map: HardwareMap = device {
        when (it.method.name) {
            "get" -> find(it.getArgument(0), it.getArgument(1))
                ?: throw IllegalArgumentException("Unable to find a hardware device with name \"${it.getArgument<Any>(1)}\" and type ${it.getArgument<Class<*>>(0).simpleName}")
            "tryGet" -> find(it.getArgument(0), it.getArgument(1))
            "getAll" -> when (it.getArgument<Class<*>>(0)) {
                LynxModule::class.java -> listOf(hub)
                VoltageSensor::class.java -> listOf(battery)
                else -> emptyList<Any>()
            }
            else -> Unlisted
        }
    }
}

/** Keeps the newest value of every telemetry row. Rows given as functions are read when asked for. */
class SimTelemetry {
    private val rows = linkedMapOf<String, () -> Any?>()
    val telemetry: Telemetry = device {
        when (it.method.name) {
            "addData" -> {
                val args = it.rawArguments
                val label = args[0] as String
                val value = args[1]
                rows[label] = when {
                    args.size > 2 -> { val text = (value as String).format(*(args[2] as Array<*>)); { text } }
                    value is Func<*> -> { { value.value() } }
                    else -> { { value } }
                }
                null
            }
            "clear", "clearAll" -> { rows.clear(); null }
            "update" -> true
            else -> Unlisted
        }
    }
    operator fun get(label: String): String? = rows[label]?.let { read -> runCatching { read().toString() }.getOrElse { "?" } }
    fun all(): List<Pair<String, String>> = rows.keys.toList().map { it to (get(it) ?: "") }
}
