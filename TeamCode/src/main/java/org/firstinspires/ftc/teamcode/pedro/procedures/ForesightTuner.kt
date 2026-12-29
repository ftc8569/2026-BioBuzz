package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import java.util.function.Function
import kotlin.math.abs

class ForesightTuner(
    private val localizerFunction: Function<HardwareMap, Localizer>,
    private val drivetrainFunction: Function<HardwareMap, Drivetrain>
) : Procedure("Foresight Tuner", "A procedure for tuning the Foresight Algorithm.") {

    private fun prompt(name: String, description: String, default: Double): Double {
        val form = inputs(name, description)
        val field = form.d(name).withDefault(default)
        awaitInputs(form)
        return field.get()
    }

    @Throws(InterruptedException::class)
    override fun run() {
        val distance = prompt("Distance", "Distance in inches for the forward and strafe velocity trials.", 48.0)
        val forwardVelocity = velocity(ForesightAxis.FORWARD, distance)
        val strafeVelocity = velocity(ForesightAxis.STRAFE, distance)
        val speed = prompt("Velocity", "Target speed in inches per second for the deceleration trials.", 30.0)
        val forwardDeceleration = deceleration(ForesightAxis.FORWARD, speed)
        val strafeDeceleration = deceleration(ForesightAxis.STRAFE, speed)
        val headingBrake = braking(ForesightAxis.HEADING, ForesightTrials(ForesightAxis.HEADING),
            "The robot turns back and forth at different speeds.")
        val heading = response(ForesightAxis.HEADING).kp(18.25)
        val travel = prompt("Distance",
            "Distance in inches for the braking trials. Allow at least 15 inches for accurate results.", 36.0)
            .coerceAtLeast(15.0)
        val forward = braking(ForesightAxis.FORWARD, ForesightTrials(ForesightAxis.FORWARD, travel, headingBrake, heading),
            "The robot drives forward and backward at different speeds. Allow at least $travel inches ahead, plus space behind and on both sides.")
        val strafe = braking(ForesightAxis.STRAFE, ForesightTrials(ForesightAxis.STRAFE, travel, headingBrake, heading),
            "The robot strafes at different speeds. Allow at least $travel inches to both sides, plus space ahead and behind.")
        val longitudinal = response(ForesightAxis.FORWARD)
        val lateral = response(ForesightAxis.STRAFE)
        val headingLinear = headingBrake.linear
        val headingQuadratic = headingBrake.quadratic
        val forwardLinear = forward.linear
        val forwardQuadratic = forward.quadratic
        val strafeLinear = strafe.linear
        val strafeQuadratic = strafe.quadratic
        val forwardTranslationalPrimary = longitudinal.kp(10.2)
        val forwardTranslationalSecondary = longitudinal.kp(6.2)
        val strafeTranslationalPrimary = lateral.kp(10.2)
        val strafeTranslationalSecondary = lateral.kp(6.2)
        val coast = longitudinal.coast
        val brake = longitudinal.brake

        result("maxAchievableForwardVelocity", forwardVelocity)
        result("maxAchievableStrafeVelocity", strafeVelocity)
        result("naturalForwardDeceleration", forwardDeceleration)
        result("naturalStrafeDeceleration", strafeDeceleration)
        result("headingBrakingLinearCoefficient", headingLinear)
        result("headingBrakingQuadraticCoefficient", headingQuadratic)
        result("heading kP", heading)
        result("forwardBrakingLinearCoefficient", forwardLinear)
        result("forwardBrakingQuadraticCoefficient", forwardQuadratic)
        result("strafeBrakingLinearCoefficient", strafeLinear)
        result("strafeBrakingQuadraticCoefficient", strafeQuadratic)
        result("forwardTranslational Primary kP", forwardTranslationalPrimary)
        result("forwardTranslational Secondary kP", forwardTranslationalSecondary)
        result("strafeTranslational Primary kP", strafeTranslationalPrimary)
        result("strafeTranslational Secondary kP", strafeTranslationalSecondary)
        result("coast kV", coast)
        result("brake kV", brake)

        code(Language.JAVA, """
            public static ForesightConfig foresightConfig = new ForesightConfig(
                        c -> {
                            Controller primaryTranslationalForward = Controller.proportional($forwardTranslationalPrimary);
                            Controller secondaryTranslationalForward = Controller.proportional($forwardTranslationalSecondary);
                            Controller primaryTranslationalLateral = Controller.proportional($strafeTranslationalPrimary);
                            Controller secondaryTranslationalLateral = Controller.proportional($strafeTranslationalSecondary);

                            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                            c.coast.set(Controller.proportionalFeedforward($coast));
                            c.brake.set(Controller.proportionalFeedforward($brake));

                            c.headingFeedback.set(Controller.proportional($heading));
                            c.headingBrakeCoefficients.set(Vector2D.cartesian($headingLinear, $headingQuadratic));

                            c.linearBrakeCoefficients.set(Matrix.diag($forwardLinear, $strafeLinear));
                            c.quadraticBrakeCoefficients.set(Matrix.diag($forwardQuadratic, $strafeQuadratic));

                            c.maxAchievableForwardVelocity.set($forwardVelocity);
                            c.maxAchievableStrafeVelocity.set($strafeVelocity);
                            c.naturalForwardDeceleration.set($forwardDeceleration);
                            c.naturalStrafeDeceleration.set($strafeDeceleration);

                            // Not tuned. Without it an auto can stop short of its last pose: docs/simulation.md
                            c.timeoutConstraint.set(1000.0);
                        }
                );
        """.trimIndent())
    }

    private val ForesightAxis.label get() = when (this) {
        ForesightAxis.FORWARD -> "Forward"
        ForesightAxis.STRAFE -> "Strafe"
        ForesightAxis.HEADING -> "Heading"
    }

    /** Each Pedro prompt gets its own hardware context, pose zero and driver start gate. */
    private inner class Trial<T>(
        name: String, description: String, val axis: ForesightAxis,
        private val measure: Trial<T>.() -> T
    ) : TuningOpMode<T>(name, description, false) {
        lateinit var localizer: Localizer
        lateinit var drive: Drivetrain

        override fun runTuningOpMode(): T {
            localizer = localizerFunction.apply(hardwareMap)
            drive = drivetrainFunction.apply(hardwareMap)
            localizer.setPose(Pose.zero())
            localizer.update()
            Thread.sleep(1000)
            waitForStart()
            checkActive()
            localizer.setPose(Pose.zero())
            localizer.update()
            try {
                return measure()
            } catch (failure: Throwable) {
                drive.stop()
                throw failure
            }
        }

        private fun checkActive() {
            if (isStopRequested) throw InterruptedException("Foresight calibration stopped")
        }

        fun sample() {
            checkActive()
            localizer.update()
        }

        fun speed() = when (axis) {
            ForesightAxis.FORWARD -> localizer.twist().toVector2D().x()
            ForesightAxis.STRAFE -> localizer.twist().toVector2D().y()
            ForesightAxis.HEADING -> localizer.velocity().omega
        }
    }

    private fun velocity(axis: ForesightAxis, distance: Double): Double {
        val forward = axis == ForesightAxis.FORWARD
        val motion = if (forward) "forward" else "left"
        return runOpMode(Trial<Double>("Max ${axis.label} Velocity",
            "The robot drives $motion for $distance inches and will likely drift past that position.", axis) {
            val speeds = ForesightSpeed()
            val power = axis.powers(1.0)
            while (true) {
                sample()
                val pose = localizer.pose()
                if (abs(if (forward) pose.x() else pose.y()) > distance) break
                drive.drive(power, forward)
                speeds.record(speed())
            }
            drive.stop()
            speeds.average()
        })
    }

    private fun deceleration(axis: ForesightAxis, target: Double): Double {
        val forward = axis == ForesightAxis.FORWARD
        val motion = if (forward) "forward" else "left"
        return runOpMode(Trial<Double>("${axis.label} Deceleration",
            "The robot drives $motion to $target inches per second, then coasts to a stop.", axis) {
            val power = axis.powers(1.0)
            var speed: Double
            do {
                drive.drive(power, false)
                sample()
                speed = speed()
            } while (abs(speed) <= target)
            val tracker = ForesightDeceleration(speed, System.nanoTime())
            drive.stop(false)
            do {
                if (!forward) drive.stop(false)
                sample()
                if (forward) drive.stop(false)
                speed = speed()
            } while (!tracker.sample(System.nanoTime(), speed))
            drive.stop(false)
            tracker.average()
        })
    }

    private fun response(axis: ForesightAxis): ForesightResponse {
        val name = if (axis == ForesightAxis.HEADING) "Heading Tuner" else "${axis.label} Translational"
        val motion = when (axis) {
            ForesightAxis.HEADING -> "spin in place for a couple of seconds"
            ForesightAxis.FORWARD -> "move 12–24 inches forward"
            ForesightAxis.STRAFE -> "move 12–24 inches laterally"
        }
        return runOpMode(Trial<ForesightResponse>(name, "The robot will $motion to measure its response.", axis) {
            val power = axis.powers(ForesightResponse.POWER)
            val zero = DrivePowers(0.0, 0.0, 0.0)
            val times = ArrayList<Double>()
            val velocities = ArrayList<Double>()
            val timer = ElapsedTime()
            do {
                drive.drive(power, false)
                sample()
                times.add(timer.seconds())
                velocities.add(abs(speed()))
            } while (timer.seconds() < ForesightResponse.RUNTIME)
            drive.drive(zero, false)
            drive.drive(zero, true)
            ForesightResponse.fit(times, velocities)
        })
    }

    private fun braking(axis: ForesightAxis, trials: ForesightTrials, description: String) =
        runOpMode(Trial<ForesightBrake>("${axis.label} Braking", description, axis) {
            val timer = ElapsedTime()
            if (axis != ForesightAxis.HEADING) drive.drive(trials.initial(), false)
            while (!trials.done) {
                sample()
                val pose = localizer.pose()
                val velocity = localizer.velocity()
                val power = trials.update(
                    timer.seconds(), pose.x(), pose.y(), pose.heading(),
                    velocity.toVector2D().magnitude(), velocity.omega
                )
                if (power != null) drive.drive(power, false) else drive.stop()
            }
            trials.fit()
        })
}
