package org.firstinspires.ftc.teamcode.teleop.controls

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem

/** Hold Y for manual shooting; preset adjustments happen once per D-pad press. */
internal class ShooterControls(initialRpm: Double = DEFAULT_RPM) {
    private companion object {
        const val DEFAULT_RPM = 0.365 * ShooterSubsystem.MAX_MOTOR_RPM
        // Keep the existing 0.5% presets selectable, including the 3240 RPM calibration.
        val targets = ((0..200).map { it * ShooterSubsystem.MAX_MOTOR_RPM / 200 } + listOf(800.0, 2000.0))
            .distinct().sorted()
    }

    private var selected = targets.indexOf(initialRpm).also { require(it >= 0) }
    val preset: Double get() = targets[selected] / ShooterSubsystem.MAX_MOTOR_RPM
    var mode = ControlMode.VELOCITY_LQR
        private set
    val velocityTargetRpm: Double?
        get() = if (mode == ControlMode.VELOCITY_LQR) targets[selected] else null
    private val increase = PressEdge()
    private val decrease = PressEdge()

    fun update(y: Boolean, up: Boolean, down: Boolean) {
        mode = if (y) ControlMode.MANUAL_POWER else ControlMode.VELOCITY_LQR
        if (increase.sample(up) && !down && selected < targets.lastIndex) selected++
        if (decrease.sample(down) && !up && selected > 0) selected--
    }

    fun requestedPower(reverse: Boolean, velocityShoot: Boolean): Double = when {
        reverse -> -0.8
        mode == ControlMode.MANUAL_POWER || velocityShoot -> preset
        else -> 0.0
    }
}
