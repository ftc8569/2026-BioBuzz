package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.algorithm.Algorithm
import com.pedropathing.api.Paths.curve
import com.pedropathing.api.Paths.line
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.follower.Follower
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.pedropathing.paths.interpolator.Interpolator
import com.pedropathing.tuning.autotune.DisplayName
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode
import com.pedropathing.utils.Angle
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import java.util.function.Function
import java.util.function.Supplier
import kotlin.math.PI

class Tests(
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>?,
    private val localizerFunction: Function<HardwareMap, Localizer>?,
    private val algorithmSupplier: Supplier<Algorithm>?,
) : Procedure("Tests", "A procedure for testing the Follower.") {
    enum class Test(val title: String, val description: String) {
        @DisplayName("Hold Test")
        HOLD("Hold Test", "Tests the Follower's ability to hold a position."),
        @DisplayName("Line Test")
        LINE("Line Test", "Tests the Follower's ability to follow a line."),
        @DisplayName("Curve Test")
        CURVED("Curve Test", "Tests the Follower's ability to follow a curve."),
        @DisplayName("Interpolation Test")
        INTERPOLATION_CURVED("Interpolation Curve Test", "Tests the Follower's ability to follow a curve with several interpolations."),
        @DisplayName("Localization Test")
        LOCALIZATION("Localization Test", "Verifies localization and manual control."),
        @DisplayName("Odometry Test")
        ODOMETRY("Odometry Test", "Verifies odometry pod directions and resolution."),
        @DisplayName("Driving Test")
        DRIVING("Driving Test", "Tests raw drivetrain control without localization."),
        @DisplayName("Pose Test")
        POSE("Pose Test", "Verifies localizer output without a drivetrain."),
    }

    @Throws(InterruptedException::class)
    override fun run() {
        val inputs = inputs("Select", "Select")
        val selected = inputs.e("Test", Test::class.java).withDefault(Test.LINE)
        // Keep the original tuning form. The motion tests always use the fixed
        // 48-inch calibration paths, regardless of the displayed distance.
        inputs.d("Distance").withDefault(CHECK_DISTANCE)
        awaitInputs(inputs)
        val test = selected.get()
        val completed = runOpMode(mode(test))
        if (test == Test.ODOMETRY && !completed) {
            abort("Failed odometry test. Please check your odometry pods and ensure they are functioning correctly.")
        }
        result("Completed", completed)
    }

    private fun mode(test: Test): TuningOpMode<Boolean> {
        fun drive() = requireNotNull(drivetrainFunction) { "Drivetrain is required for ${test.title}." }
        fun localize() = requireNotNull(localizerFunction) { "Localizer is required for ${test.title}." }
        return when (test) {
            Test.DRIVING -> ManualCheck(test, drive(), null)
            Test.POSE -> ManualCheck(test, null, localize())
            Test.LOCALIZATION -> ManualCheck(test, drive(), localize())
            Test.ODOMETRY -> TestsOdometry(drive(), localize())
            else -> {
                val algorithm = requireNotNull(algorithmSupplier) { "Algorithm is required for ${test.title}." }
                val drivetrain = drive()
                val localizer = localize()
                FollowerCheck(test) { map -> Follower(localizer.apply(map), drivetrain.apply(map), algorithm.get()) }
            }
        }
    }
}

private const val CHECK_DISTANCE = 48.0

/** Build both paths once. The outbound leg is followed first, then the two alternate. */
internal class CheckPaths(test: Tests.Test) {
    private val outward: Path
    private val back: Path
    private var current: Path? = null

    init {
        val origin = Pose.zero()
        val corner = Pose(CHECK_DISTANCE, 0.0, 0.0)
        val far = Pose(CHECK_DISTANCE, CHECK_DISTANCE)
        when (test) {
            Tests.Test.LINE -> {
                outward = line(origin, corner).constant(0.0)
                back = line(corner, origin).constant(0.0)
            }
            Tests.Test.CURVED -> {
                outward = curve(origin, corner, far).tangent()
                back = curve(far, corner, origin).tangent()
            }
            Tests.Test.INTERPOLATION_CURVED -> {
                outward = curve(origin, corner, far).heading { _, _ -> PI }
                back = curve(far, corner, origin).heading(
                    Interpolator.piecewise().until(0.5, Interpolator.tangent).until(1.0, Interpolator.constant(0.0))
                )
            }
            else -> error("No path for ${test.title}")
        }
    }

    fun next(atEnd: Boolean): Path? {
        if (current != null && !atEnd) return null
        current = if (current === outward) back else outward
        return current
    }
}

private class FollowerCheck(
    private val test: Tests.Test,
    private val followerFor: (HardwareMap) -> Follower,
) : TuningOpMode<Boolean>(test.title, test.description, true) {
    override fun runTuningOpMode(): Boolean {
        val follower = followerFor(hardwareMap)
        follower.setPose(Pose.zero())
        val paths = if (test == Tests.Test.HOLD) null else CheckPaths(test)
        Thread.sleep(1000)
        waitForStart()
        follower.setPose(Pose.zero())
        follower.update()
        if (paths == null) follower.hold(Pose.zero()) else follower.follow(checkNotNull(paths.next(false)))
        while (opModeIsActive()) {
            follower.update()
            paths?.next(follower.atParametricEnd())?.let { follower.follow(it) }
        }
        return true
    }
}

internal fun checkDrive(pad: Gamepad) =
    DrivePowers(-pad.left_stick_y.toDouble(), -pad.left_stick_x.toDouble(), -pad.right_stick_x.toDouble())

/** Driving, pose readout, and localization use the same manual loop with different devices. */
private class ManualCheck(
    test: Tests.Test,
    private val driveFor: Function<HardwareMap, Drivetrain>?,
    private val localizerFor: Function<HardwareMap, Localizer>?,
) : TuningOpMode<Boolean>(test.title, test.description, true) {
    override fun runTuningOpMode(): Boolean {
        val localizer = localizerFor?.apply(hardwareMap)
        val drive = driveFor?.apply(hardwareMap)
        if (drive != null) localizer?.setPose(Pose.zero())
        if (localizer != null) Thread.sleep(1000)
        waitForStart()
        localizer?.setPose(Pose.zero())
        if (drive == null) localizer?.update()
        while (opModeIsActive()) {
            drive?.drive(checkDrive(gamepad1), true)
            if (localizer != null) {
                localizer.update()
                telemetry.addData("Pose", localizer.pose())
                telemetry.update()
            }
        }
        return true
    }
}

internal enum class AxisCheck(val detail: String, val status: String) {
    FLIPPED(" Direction", "Flipped"),
    TOO_HIGH(" Resolution", "Too high"),
    TOO_LOW(" Resolution", "Too low"),
    GOOD("", "Good");

    companion object {
        fun classify(value: Double, low: Double, high: Double) = when {
            value < 0.0 -> FLIPPED
            value < low -> TOO_HIGH
            value > high -> TOO_LOW
            else -> GOOD
        }
    }
}

/** The command belongs to the phase at the beginning of the sample, including the transition frame. */
internal class OdometryCheck {
    enum class Phase { FORWARD, LEFT, TURN, IDLE }

    private var phase = Phase.FORWARD
    private var since = 0.0
    private var previous = 0.0
    private var total = 0.0
    private var passedX = false
    private var passedY = false
    private var passedHeading = false
    val passed get() = passedX && passedY && passedHeading

    var x = AxisCheck.TOO_HIGH
        private set
    var y = AxisCheck.TOO_HIGH
        private set
    var heading = AxisCheck.TOO_HIGH
        private set

    fun step(seconds: Double, pose: Pose): Phase {
        if (pose.x() != 0.0 || pose.y() != 0.0 || pose.heading() != 0.0) {
            total += Angle.normalizeSigned(pose.heading() - previous)
            previous = pose.heading()
        }
        val command = phase
        if (phase == Phase.IDLE) {
            x = AxisCheck.classify(pose.x(), 2.0, 144.0)
            y = AxisCheck.classify(pose.y(), 2.0, 144.0)
            heading = AxisCheck.classify(total, 0.02, 2 * PI)
            passedX = passedX || x == AxisCheck.GOOD
            passedY = passedY || y == AxisCheck.GOOD
            passedHeading = passedHeading || heading == AxisCheck.GOOD
        } else if (seconds - since > 1.0) {
            since = seconds
            phase = when (phase) {
                Phase.FORWARD -> Phase.LEFT
                Phase.LEFT -> {
                    previous = pose.heading()
                    total = 0.0
                    Phase.TURN
                }
                Phase.TURN -> Phase.IDLE
                Phase.IDLE -> Phase.IDLE
            }
        }
        return command
    }
}

internal class TestsOdometry(
    private val driveFor: Function<HardwareMap, Drivetrain>,
    private val localizerFor: Function<HardwareMap, Localizer>,
) : TuningOpMode<Boolean>(Tests.Test.ODOMETRY.title, Tests.Test.ODOMETRY.description, true) {
    override fun runTuningOpMode(): Boolean {
        val localizer = localizerFor.apply(hardwareMap)
        val drive = driveFor.apply(hardwareMap)
        localizer.setPose(Pose.zero())
        Thread.sleep(1000)
        waitForStart()
        localizer.setPose(Pose.zero())
        val check = OdometryCheck()
        val timer = ElapsedTime()
        while (opModeIsActive()) {
            localizer.update()
            val pose = localizer.pose()
            when (check.step(timer.seconds(), pose)) {
                OdometryCheck.Phase.FORWARD -> drive.drive(DrivePowers(POWER, 0.0, 0.0), false)
                OdometryCheck.Phase.LEFT -> drive.drive(DrivePowers(0.0, POWER, 0.0), false)
                OdometryCheck.Phase.TURN -> drive.drive(DrivePowers(0.0, 0.0, POWER), false)
                OdometryCheck.Phase.IDLE -> {
                    drive.drive(DrivePowers.zero(), true)
                    telemetry.addData("Test", "Completed")
                    report("xPod", check.x)
                    report("yPod", check.y)
                    report("Heading", check.heading)
                }
            }
            telemetry.addData("Pose", pose)
            telemetry.update()
        }
        return check.passed
    }

    private fun report(axis: String, check: AxisCheck) {
        telemetry.addData(axis + check.detail, check.status)
    }

    companion object {
        @JvmField var POWER = 0.5
    }
}
