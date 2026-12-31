package org.firstinspires.ftc.teamcode.autos

import com.bylazar.configurables.annotations.Configurable
import dev.frozenmilk.sinister.loading.Pinned

/**
 * Panels > Configurables > TipAutoTuning, for the backup tip autos: set before INIT. Lengths in inches,
 * red side. The turret's own settings are TeleOp's, in MatchTeleOpTuning.
 */
@Configurable
@Pinned
class TipAutoTuning {
    @Pinned
    companion object {
        /** Flywheel speed of every launch. Above 2500 the flywheels fall back to the older, uncalibrated model. */
        @JvmField @Volatile var shooterRpm = 2500.0
        /** Hood servo, 0.40 (steep) to 0.82 (flat). TeleOp starts at 0.60 too. */
        @JvmField @Volatile var hoodPosition = 0.60
        /** The most the camera may correct the aim that comes from the pose. 0: camera off. Untested; try 6 once pose aim scores. */
        @JvmField @Volatile var cameraCorrectionDegrees = 0.0
        /** The blocker's full stroke, as TeleOp waits for it. */
        @JvmField @Volatile var blockerOpenMillis = 700L
        /** The longest feed for 4 POLLEN. It ends sooner when the storage beams see the robot empty. */
        @JvmField @Volatile var feedS = 6.0
        /** The robot's center at the start, its back touching the audience wall: half its length. */
        @JvmField @Volatile var startY = 9.0389
        /** Launch spot by the rear wall. An 18 in robot has 2 in to the rear FLOWER, 1.5 to the wall and 0.2 to the center line. */
        @JvmField @Volatile var rearX = 59.0
        @JvmField @Volatile var rearY = 128.5
        /** Where the drive to a FLOWER ends, from its center to the robot's: just short of touching. */
        @JvmField @Volatile var flowerReach = 12.4
        /** The longest pickup at a FLOWER, bar movement included. */
        @JvmField @Volatile var pickupS = 1.8
        /** Pressing in at the garden's wall. */
        @JvmField @Volatile var gardenS = 0.7
        @JvmField @Volatile var pushPower = 0.25
        @JvmField @Volatile var driveSpeed = 50.0
        /** Flywheels start this far before the launch spot. 0: only once there. */
        @JvmField @Volatile var preSpinInches = 45.0
        /** Kept for the drive to the parking spot when a further trip is only insurance. */
        @JvmField @Volatile var parkReserveS = 3.0
        /** All motion ends here (G403). */
        @JvmField @Volatile var endS = 29.7
    }
}
