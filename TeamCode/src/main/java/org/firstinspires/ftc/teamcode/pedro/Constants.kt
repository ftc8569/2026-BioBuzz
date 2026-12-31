package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.algorithm.Foresight
import com.pedropathing.algorithm.ForesightConfig
import com.pedropathing.controllers.Controller
import com.pedropathing.follower.Follower
import com.pedropathing.localization.Localizer
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.math.Matrix
import com.pedropathing.math.Vector2D
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.drivetrains.MecanumConfig
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit

object Constants {
    // Raw Pinpoint heading increases during a physical CCW turn.
    const val PINPOINT_HEADING_DIRECTION = 1.0

    @JvmStatic fun createPinpointLocalizer(hardware: HardwareMap): Localizer =
        PinpointHeadingLocalizer(PinpointLocalizer(hardware, localizerConfig))

    @JvmStatic fun create(hardware: HardwareMap) =
        create(createPinpointLocalizer(hardware), Mecanum(hardware, drivetrainConfig))

    @JvmStatic fun create(hardware: HardwareMap, checkSample: Runnable, maxSpeed: Double): Follower {
        val localizer = PinpointHeadingLocalizer(PinpointLocalizer(hardware, localizerConfig), checkSample)
        // A speed limit belongs to one route. Never mutate a concurrently simulated follower.
        val config = if (maxSpeed.isFinite()) newForesightConfig().apply { maxVelocityConstraint.set(maxSpeed) }
            else foresightConfig
        return Follower(localizer, Mecanum(hardware, drivetrainConfig), Foresight(config))
    }

    @JvmStatic fun create(localizer: Localizer, drivetrain: Drivetrain) =
        Follower(localizer, drivetrain, Foresight(foresightConfig))

    @JvmField val drivetrainConfig = MecanumConfig { c ->
        c.frontLeftName.set("driveFL")
        c.frontRightName.set("driveFR")
        c.backLeftName.set("driveBL")
        c.backRightName.set("driveBR")
        // The two left motors are reversed, matching the TeleOp drive mix.
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE)
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD)
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE)
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD)
        c.manualBrakeMode.set(true)
    }

    @JvmField val localizerConfig = pinpointConfig(false)

    fun createTeleOpPinpoint(hardware: HardwareMap): Localizer =
        PinpointHeadingLocalizer(PinpointLocalizer(hardware, pinpointConfig(true)))

    private fun pinpointConfig(resetOnInit: Boolean) = PinpointConfig { c ->
        if (resetOnInit) c.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU)
        c.name.set("pinpoint")
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
        // Sideswipe wiring: X reads strafe, Y reads forward. Magnitudes are
        // physical hole counts. Signs checked against the in-place turn trace.
        c.xPodOffset.set(-15.75 * 8.0)  // Strafe pod, 126 mm aft
        c.yPodOffset.set(3.0 * 8.0)    // Forward pod, 24 mm right
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED)
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED)
        c.globalDistanceUnit.set(DistanceUnit.INCH)
        c.offsetUnits.set(DistanceUnit.MM)
    }

    // Tuned Foresight settings from the manual-shooter branch.
    @JvmField val foresightConfig = newForesightConfig()

    private fun newForesightConfig() = ForesightConfig { c ->
        val primaryTranslationalForward = Controller.proportional(0.28906605721852313)
        val secondaryTranslationalForward = Controller.proportional(0.10680218415494071)
        val primaryTranslationalLateral = Controller.proportional(0.4724357900333263)
        val secondaryTranslationalLateral = Controller.proportional(0.17455240070051004)

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward))
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral))

        c.coast.set(Controller.proportionalFeedforward(0.011556465715348165))
        c.brake.set(Controller.proportionalFeedforward(0.00982299585804594))

        c.headingFeedback.set(Controller.proportional(4.230913749290777))
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05623561406019874, 0.0044157663150905255))

        c.linearBrakeCoefficients.set(Matrix.diag(0.10013157211093868, 0.06569808318998005))
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010291978739261542, 0.0016436628154132236))

        c.maxAchievableForwardVelocity.set(82.54744990234515)
        c.maxAchievableStrafeVelocity.set(69.03537164271943)
        c.naturalForwardDeceleration.set(43.902269745087004)
        c.naturalStrafeDeceleration.set(74.03666599198603)

        // Pedro holds the end pose from 97.5% of a path and reports "not busy" once settled or
        // after this many ms. Its default of 100 ms can end an auto, and cut the motors, before the
        // robot has arrived: 2 to 3 in short in the simulator (docs/simulation.md).
        c.timeoutConstraint.set(1000.0)
    }
}
