package org.firstinspires.ftc.teamcode.autos

import org.firstinspires.ftc.teamcode.teleop.controls.readTurretCalibration
import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.math.Pose
import dev.frozenmilk.sinister.loading.Pinned
import org.firstinspires.ftc.teamcode.commands.isNearPose
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning
import org.firstinspires.ftc.teamcode.teleop.controls.TurretControl

/** Per-shot turret targets measured with the chassis at the route's shot pose. */
@Configurable @Pinned
class AutoShotTuning {
    @Pinned companion object {
        @JvmField @Volatile var basicRedDegrees = Double.NaN
        @JvmField @Volatile var basicBlueDegrees = Double.NaN
        @JvmField @Volatile var redCloseDegrees = Double.NaN
        @JvmField @Volatile var redFarDegrees = Double.NaN
        @JvmField @Volatile var blueCloseDegrees = Double.NaN
        @JvmField @Volatile var blueFarDegrees = Double.NaN
        @JvmField @Volatile var redCollectionFirstDegrees = Double.NaN
        @JvmField @Volatile var redCollectionSecondDegrees = Double.NaN
        @JvmField @Volatile var blueCollectionFirstDegrees = Double.NaN
        @JvmField @Volatile var blueCollectionSecondDegrees = Double.NaN
    }
}

internal class AutoTurret(private val hardware: TurretHardware) {
    private val control = TurretControl()
    private var referencePressed = false

    fun reference(pressed: Boolean, clearCache: () -> Unit) {
        if (pressed && !referencePressed) {
            clearCache()
            hardware.sample()
            control.center(hardware.ticks)
        }
        referencePressed = pressed
    }

    fun aim(targetDegrees: Double, expectedPose: Pose, actualPose: Pose): Boolean {
        val calibration = readTurretCalibration()
        val leftSign = MatchTeleOpTuning.turretLeftSign
        val rightSign = MatchTeleOpTuning.turretRightSign
        if (!calibration.valid || targetDegrees !in calibration.minDegrees..calibration.maxDegrees ||
            (leftSign != 1 && leftSign != -1) || (rightSign != 1 && rightSign != -1)) {
            hardware.write(0.0, leftSign, rightSign)
            return false
        }
        hardware.sample()
        val target = targetDegrees.takeIf { isNearPose(actualPose, expectedPose, 2.0, 3.0) }
        hardware.write(control.track(hardware.ticks, target, calibration), leftSign, rightSign)
        return control.ready
    }

    fun stop() = hardware.stop()
}
