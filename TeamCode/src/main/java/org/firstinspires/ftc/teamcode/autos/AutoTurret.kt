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

internal class AutoTurret(private val hardware: TurretHardware, private val clockMillis: () -> Long) {
    private val calibration = readTurretCalibration()
    private val control = TurretControl(calibration)
    private val leftSign = MatchTeleOpTuning.turretLeftSign
    private val rightSign = MatchTeleOpTuning.turretRightSign

    fun aim(targetDegrees: Double, expectedPose: Pose, actualPose: Pose): Boolean {
        if (!TurretHardware.validSigns(leftSign, rightSign) || !isNearPose(actualPose, expectedPose, 2.0, 3.0)) return false
        val position = calibration.position(targetDegrees) ?: return false
        hardware.write(position, leftSign, rightSign)
        val now = clockMillis()
        control.committed(position, now)
        return control.ready(position, now)
    }

    fun stop() {
        control.reset()
        hardware.stop()
    }
}
