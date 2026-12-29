package org.firstinspires.ftc.teamcode.autodog

import com.pedropathing.localization.Localizer
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.pedro.Constants

/**
 * The robot pose for the auto dog, from the same Pinpoint localizer the team TeleOp and
 * the autos use (Constants.createPinpointLocalizer). That localizer already turns this
 * robot's clockwise-positive Pinpoint heading into the usual counterclockwise one, so the
 * heading must not be negated again here. Inches and radians, like the rest of the team code.
 */
class ChaseOdometry(private val localizer: Localizer) {
    constructor(hardwareMap: HardwareMap) : this(Constants.createPinpointLocalizer(hardwareMap))

    fun setStart(xInches: Double, yInches: Double, headingRadians: Double) =
        localizer.setPose(Pose(xInches, yInches, headingRadians))

    /** Standalone modes use center-origin inches, unlike Pedro's corner-origin autos. */
    internal fun readTracker(): TrackerPose {
        val p = read()
        return TrackerPose(
            p.x() * FieldFrame.INCH + FieldFrame.HALF,
            p.y() * FieldFrame.INCH + FieldFrame.HALF,
            p.heading(),
        )
    }

    /** Asks the Pinpoint for a fresh reading. Call once per loop. */
    fun read(): Pose {
        localizer.update()
        return localizer.state().pose()
    }
}
