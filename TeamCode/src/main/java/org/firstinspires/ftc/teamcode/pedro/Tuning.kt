package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.algorithm.Foresight
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.Tuner
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests

object Tuning {
    private fun drive(hardware: HardwareMap) = Mecanum(hardware, Constants.drivetrainConfig)

    @Tuner @JvmStatic fun mecanumTuner(): Procedure = MecanumTuner()
    @Tuner @JvmStatic fun pinpointTuner(): Procedure = PinpointTuner()
    @Tuner @JvmStatic fun foresightTuner(): Procedure =
        ForesightTuner(Constants::createPinpointLocalizer, ::drive)

    @Tuner @JvmStatic fun tests(): Procedure =
        Tests(::drive, Constants::createPinpointLocalizer) { Foresight(Constants.foresightConfig) }
}
