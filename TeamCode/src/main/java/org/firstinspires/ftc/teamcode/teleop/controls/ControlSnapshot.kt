package org.firstinspires.ftc.teamcode.teleop.controls

import com.qualcomm.robotcore.hardware.Gamepad

/** Sample on every frame, including frames where another command has priority. */
internal class PressEdge {
    private var held = false

    fun sample(pressed: Boolean): Boolean {
        val edge = pressed && !held
        held = pressed
        return edge
    }
}

/** Owned by the OpMode. Commands read the same values until the next frame begins. */
internal data class ControlSnapshot(
    var x: Boolean = false, var y: Boolean = false, var a: Boolean = false, var b: Boolean = false,
    var dpad_up: Boolean = false, var dpad_down: Boolean = false,
    var left_bumper: Boolean = false, var right_bumper: Boolean = false,
    var left_stick_button: Boolean = false, var right_stick_button: Boolean = false,
    var left_stick_x: Float = 0f, var left_stick_y: Float = 0f, var right_stick_x: Float = 0f,
    var left_trigger: Float = 0f, var right_trigger: Float = 0f,
    var dpad_left: Boolean = false, var dpad_right: Boolean = false,
    var back: Boolean = false
) {
    fun capture(g: Gamepad) {
        x = g.x
        y = g.y
        a = g.a
        b = g.b
        dpad_up = g.dpad_up
        dpad_down = g.dpad_down
        left_bumper = g.left_bumper
        right_bumper = g.right_bumper
        left_stick_button = g.left_stick_button
        right_stick_button = g.right_stick_button
        left_stick_x = g.left_stick_x
        left_stick_y = g.left_stick_y
        right_stick_x = g.right_stick_x
        left_trigger = g.left_trigger
        right_trigger = g.right_trigger
        dpad_left = g.dpad_left
        dpad_right = g.dpad_right
        back = g.back
    }
}
