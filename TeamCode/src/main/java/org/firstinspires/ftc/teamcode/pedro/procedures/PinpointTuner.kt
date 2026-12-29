package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.math.Pose
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import java.util.OptionalDouble
import kotlin.math.abs

class PinpointTuner : Procedure("Pinpoint Tuner", "A procedure for tuning the Pinpoint localizer.") {
    enum class PodType { SWING_ARM, FOUR_BAR, CUSTOM }

    @Throws(InterruptedException::class)
    override fun run() {
        val form = inputs("Setup", "Set Pinpoint HardwareMap Name and Odometry Pod Type")
        val nameInput = form.s("HardwareMap Name").withDefault("pinpoint")
        val podInput = form.e("Odometry Pod Type", PodType::class.java).withDefault(PodType.FOUR_BAR)
        awaitInputs(form)
        val hardwareName = nameInput.get()
        val pod = podInput.get()
        val scalar = if (pod == PodType.CUSTOM) {
            val custom = inputs("Custom Scalar Identification Push Distance",
                "Set the distance you will push your robot forward in inches")
            val distance = custom.d("Distance").withDefault(48.0)
            awaitInputs(custom)
            OptionalDouble.of(runOpMode(PinpointCustomPodScalar(distance.get(), hardwareName)))
        } else OptionalDouble.empty()

        fun reversed(axis: PinpointDirection.Axis) =
            runOpMode(PinpointDirection(axis, hardwareName, pod, scalar))

        val forward = reversed(PinpointDirection.Axis.FORWARD)
        val strafe = reversed(PinpointDirection.Axis.STRAFE)
        val offsets = runOpMode(PinpointOffsets(hardwareName, pod, scalar, forward, strafe))
        val settings = PinpointSettings(hardwareName, pod, scalar, forward, strafe)

        result("name", hardwareName)
        if (scalar.isPresent) {
            result("podType", "Custom")
            result("ticksPerUnit", scalar.asDouble)
        } else result("podType", settings.preset)
        result("xPodDirection", settings.xDirection)
        result("yPodDirection", settings.yDirection)
        result("xPodOffset", offsets[0])
        result("yPodOffset", offsets[1])
        code(Language.JAVA, settings.code(offsets))
    }
}

/** Custom ticks per inch and SDK presets are mutually exclusive. */
internal class PinpointSettings(
    private val hardwareName: String,
    pod: PinpointTuner.PodType,
    private val scalar: OptionalDouble,
    forwardReversed: Boolean = false,
    strafeReversed: Boolean = false
) {
    val xDirection = if (forwardReversed) EncoderDirection.REVERSED else EncoderDirection.FORWARD
    val yDirection = if (strafeReversed) EncoderDirection.REVERSED else EncoderDirection.FORWARD
    val preset = if (pod == PinpointTuner.PodType.SWING_ARM) GoBildaOdometryPods.goBILDA_SWINGARM_POD
        else GoBildaOdometryPods.goBILDA_4_BAR_POD

    fun config(measureOffsets: Boolean) = PinpointConfig { c ->
        c.name.set(hardwareName)
        c.xPodDirection.set(xDirection)
        c.yPodDirection.set(yDirection)
        c.xPodOffset.set(0.0)
        c.yPodOffset.set(0.0)
        if (scalar.isPresent) {
            c.encoderResolutionUnit.set(DistanceUnit.INCH)
            c.ticksPerUnit.set(scalar)
            if (measureOffsets) c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU)
        } else c.podType.set(preset)
        if (measureOffsets) {
            c.globalDistanceUnit.set(DistanceUnit.INCH)
            c.offsetUnits.set(DistanceUnit.INCH)
        }
    }

    fun code(offsets: List<Double>): String = buildString {
        appendLine("public static PinpointConfig localizerConfig = new PinpointConfig(c -> {")
        appendLine("    c.name.set(${javaHardwareName(hardwareName)});")
        if (scalar.isPresent) {
            appendLine("    c.ticksPerUnit.set(OptionalDouble.of(${scalar.asDouble}));")
        } else {
            appendLine("    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.${preset.name});")
        }
        appendLine("    c.xPodOffset.set(${offsets[0]});")
        appendLine("    c.yPodOffset.set(${offsets[1]});")
        appendLine("    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.${xDirection.name});")
        appendLine("    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.${yDirection.name});")
        appendLine("    c.globalDistanceUnit.set(DistanceUnit.INCH);")
        appendLine("    c.offsetUnits.set(DistanceUnit.INCH);")
        append("});")
    }
}

internal fun podScalar(ticks: Double, distance: Double) = abs(ticks / distance)

internal class PinpointCustomPodScalar(distance: Double?, private val hardwareName: String) : TuningOpMode<Double>(
    "Custom Scalar Identification",
    "Determines the scalar for the custom pods of the Pinpoint localizer. \n" +
        "Push your robot forward $distance inches exactly and then stop the Opmode",
    true
) {
    private val inches = requireNotNull(distance)

    @Throws(InterruptedException::class)
    override fun runTuningOpMode(): Double {
        val config = PinpointConfig { c ->
            c.name.set(hardwareName)
            c.ticksPerUnit.set(OptionalDouble.of(1.0))
            c.xPodDirection.set(EncoderDirection.FORWARD)
            c.yPodDirection.set(EncoderDirection.FORWARD)
            c.xPodOffset.set(0.0)
            c.yPodOffset.set(0.0)
        }
        val localizer = PinpointLocalizer(hardwareMap, config)
        localizer.setPose(Pose.zero())
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        while (!isStopRequested) localizer.update()
        return podScalar(localizer.pose().x(), inches)
    }
}

internal class PinpointDirection(
    private val axis: Axis, hardwareName: String, podType: PinpointTuner.PodType, scalar: OptionalDouble
) : TuningOpMode<Boolean>(
    "${axis.label} Direction Identification",
    "Determines if your ${axis.label.lowercase()} pod needs to be reversed. \n" +
        "Push your robot ${axis.pushDirection} and then stop the Opmode",
    true
) {
    enum class Axis(val label: String, val pushDirection: String) {
        FORWARD("Forward", "forward"),
        STRAFE("Strafe", "to the left");

        fun displacement(pose: Pose): Double = if (this == FORWARD) pose.x() else pose.y()
    }

    private val settings = PinpointSettings(hardwareName, podType, scalar)

    @Throws(InterruptedException::class)
    override fun runTuningOpMode(): Boolean {
        val localizer = PinpointLocalizer(hardwareMap, settings.config(measureOffsets = false))
        localizer.setPose(Pose.zero())
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        // The Pinpoint can report a reset pose after Stop. Keep the preceding reading.
        var displacement = 0.0
        while (!isStopRequested) {
            localizer.update()
            if (!isStopRequested) displacement = axis.displacement(localizer.pose())
        }
        return displacement < 0.0
    }
}

/** The half-turn sweeps a diameter along the opposite axis. */
internal fun podOffsets(previous: Pose, last: Pose): List<Double> {
    val pose = if (last.x() == 0.0 && last.y() == 0.0) previous else last
    return listOf(-pose.y() / 2.0, -pose.x() / 2.0)
}

internal class PinpointOffsets(
    hardwareName: String,
    podType: PinpointTuner.PodType,
    private val scalar: OptionalDouble,
    forwardPodReversed: Boolean?,
    strafePodReversed: Boolean?
) : TuningOpMode<List<Double>>(
    "Offsets Identification",
    "Automatically identifies the offsets for your Pinpoint localizer. \n" +
        "Spin your robot in place 180 degrees counterclockwise and then stop the Opmode",
    true
) {
    private val settings = PinpointSettings(hardwareName, podType, scalar,
        requireNotNull(forwardPodReversed), requireNotNull(strafePodReversed))

    @Throws(InterruptedException::class)
    override fun runTuningOpMode(): List<Double> {
        val localizer = PinpointLocalizer(hardwareMap, settings.config(measureOffsets = true))
        if (scalar.isPresent) localizer.reset()
        localizer.setPose(Pose.zero())
        localizer.update()
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        localizer.update()
        localizer.setPose(Pose.zero())

        var previous = Pose.zero()
        while (!isStopRequested) {
            previous = localizer.pose()
            localizer.update()
            val pose = localizer.pose()
            telemetry.addData("heading", pose.heading())
            telemetry.addData("pose", pose)
            telemetry.addData("previous", previous)
            telemetry.update()
        }
        return podOffsets(previous, localizer.pose())
    }
}
