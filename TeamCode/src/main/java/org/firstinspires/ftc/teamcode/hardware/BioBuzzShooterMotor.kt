package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties
import com.qualcomm.robotcore.hardware.configuration.annotations.MotorType
import org.firstinspires.ftc.robotcore.external.navigation.Rotation

/** Installed goBILDA Yellow Jacket with 1:1 gearing and a 28-count encoder. */
@MotorType(ticksPerRev = 28.0, gearing = 1.0, maxRPM = 6000.0, orientation = Rotation.CCW)
@DeviceProperties(xmlTag = "BioBuzzShooter1To1", name = "BioBuzz shooter goBILDA 1:1")
interface BioBuzzShooterMotor
