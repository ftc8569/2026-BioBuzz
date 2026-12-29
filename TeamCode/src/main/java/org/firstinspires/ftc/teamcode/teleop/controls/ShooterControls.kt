package org.firstinspires.ftc.teamcode.teleop.controls

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import kotlin.math.roundToInt

/** Hold Y for manual shooting; preset adjustments happen once per D-pad press. */
internal class ShooterControls {
    private companion object { const val STEPS = 200 }
    private var presetSteps = (ShooterSubsystem.DEFAULT_SHOOTER_PRESET * STEPS).roundToInt()
    val preset: Double get() = presetSteps * (1.0 / STEPS)
    var mode = ControlMode.VELOCITY_LQR
        private set
    val velocityTargetRpm: Double?
        get() = if (mode == ControlMode.VELOCITY_LQR)
            preset * ShooterSubsystem.MAX_MOTOR_RPM else null
    private val increase = PressEdge()
    private val decrease = PressEdge()

    fun update(y: Boolean, up: Boolean, down: Boolean) {
        mode = if (y) ControlMode.MANUAL_POWER else ControlMode.VELOCITY_LQR
        if (increase.sample(up) && !down && presetSteps < STEPS) presetSteps++
        if (decrease.sample(down) && !up && presetSteps > 0) presetSteps--
    }

    fun requestedPower(reverse: Boolean, velocityShoot: Boolean): Double = when {
        reverse -> -0.8
        mode == ControlMode.MANUAL_POWER || velocityShoot -> preset
        else -> 0.0
    }
}
