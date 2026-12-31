package org.firstinspires.ftc.teamcode.teleop.controls

import com.bylazar.configurables.annotations.Configurable
import dev.frozenmilk.sinister.loading.Pinned
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem

@Configurable @Pinned
class MatchTeleOpTuning {
    @Pinned companion object {
        @JvmField @Volatile var enabled = true
        @JvmField @Volatile var dryAim = false
        @JvmField @Volatile var flywheelTrimGain = 0.008
        @JvmField @Volatile var useFourthBeam = false
        @JvmField @Volatile var turretFullTravelMillis = 1000L
        @JvmField @Volatile var turretLeftSign = 1
        @JvmField @Volatile var turretRightSign = 1
        @JvmField @Volatile var turretMinDegrees = -TURRET_LIMIT
        @JvmField @Volatile var turretMaxDegrees = TURRET_LIMIT
        @JvmField @Volatile var launcherYawDegrees = 0.0
        @JvmField @Volatile var launcherForwardInches = 0.0
        @JvmField @Volatile var launcherLeftInches = 0.0
        @JvmField @Volatile var releaseSeconds = 0.05
        @JvmField @Volatile var shotCalibrationRpm = ShooterSubsystem.DEFAULT_SHOOTER_PRESET * ShooterSubsystem.MAX_MOTOR_RPM
        @JvmField @Volatile var flightSeconds = 0.0
        @JvmField @Volatile var flightReferenceDistanceInches = 0.0
        @JvmField @Volatile var minShotDistanceInches = 0.0
        @JvmField @Volatile var maxShotDistanceInches = 0.0
        @JvmField @Volatile var maxShotSpeedInchesPerSecond = 6.0
        @JvmField @Volatile var maxShotTurnDegreesPerSecond = 15.0
    }
}

internal fun readTurretCalibration() = TurretCalibration(
    // Sloth can retain the wider limits from the installed APK.
    MatchTeleOpTuning.turretMinDegrees.coerceAtLeast(-TURRET_LIMIT),
    MatchTeleOpTuning.turretMaxDegrees.coerceAtMost(TURRET_LIMIT),
    MatchTeleOpTuning.turretFullTravelMillis
)
