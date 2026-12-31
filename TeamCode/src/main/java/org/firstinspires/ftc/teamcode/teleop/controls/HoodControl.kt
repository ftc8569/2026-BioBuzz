package org.firstinspires.ftc.teamcode.teleop.controls

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo

/** Mechanical limits in hundredths. Increasing the command flattens the shot. */
internal class HoodControl private constructor(private val servo: Servo) {
    private val jog = PressEdge()
    private var hundredths = DEFAULT
    private var issued: Int? = null
    val position get() = hundredths / 100.0
    val live get() = issued != null

    fun start(pad: ControlSnapshot, preview: Boolean = false) {
        jog.sample(step(pad) != 0)
        hundredths = DEFAULT
        if (!preview) commit()
    }

    /** For autos: a set position, clamped to the mechanical limits. */
    fun hold(position: Double) {
        hundredths = Math.round(position * 100).toInt().coerceIn(VERTICAL, HORIZONTAL)
        commit()
    }

    fun update(pad: ControlSnapshot, apply: Boolean = false, release: Boolean = false) {
        val delta = step(pad)
        val pressed = jog.sample(delta != 0)
        if (release) return stop()
        if (pad.x) hundredths = VERTICAL
        else if (pressed) hundredths = (hundredths + delta).coerceIn(VERTICAL, HORIZONTAL)
        if (live || apply) commit()
    }

    private fun step(pad: ControlSnapshot): Int = when {
        pad.dpad_left && pad.dpad_right -> 0
        pad.dpad_left -> -1
        pad.dpad_right -> 1
        pad.left_bumper && pad.right_bumper -> 0
        pad.left_bumper -> -5
        pad.right_bumper -> 5
        else -> 0
    }

    private fun commit() {
        if (issued == hundredths) return
        servo.position = position
        issued = hundredths
    }

    fun stop() {
        if (live) (servo as PwmControl).setPwmDisable()
        issued = null
    }

    companion object {
        private const val DEFAULT = 60
        private const val VERTICAL = 40
        private const val HORIZONTAL = 82

        fun find(map: HardwareMap): HoodControl? {
            val servo = map.tryGet(Servo::class.java, "hood") ?: return null
            if (servo !is PwmControl) return null
            servo.setPwmDisable()
            servo.pwmRange = PwmControl.PwmRange(500.0, 2500.0)
            return HoodControl(servo)
        }
    }
}
