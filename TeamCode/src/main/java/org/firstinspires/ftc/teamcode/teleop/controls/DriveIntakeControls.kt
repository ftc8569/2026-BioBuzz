package org.firstinspires.ftc.teamcode.teleop.controls

import kotlin.math.abs

/** Default-on collection assist, toggled once per left-stick button press. */
internal class DriveIntakeControls {
    var enabled = true
        private set
    private val toggle = PressEdge()

    fun update(button: Boolean) {
        if (toggle.sample(button)) enabled = !enabled
    }

    fun minimumPower(drivePower: Double): Double =
        if (enabled && abs(drivePower) > 0.5) 0.45 else 0.0
}
