package org.firstinspires.ftc.teamcode.bench

import org.firstinspires.ftc.teamcode.teleop.controls.ShooterControls
import dev.nextftc.core.commands.CommandManager
import org.firstinspires.ftc.teamcode.teleop.TeleOpTestRig
import org.mockito.ArgumentMatchers.anyDouble
import org.mockito.Mockito.doAnswer

/** Untimed integration oracle. Observe writes made by the real scheduled commands, including cached outputs. */
object MatchReplay {
    @JvmStatic fun main(args: Array<String>) {
        for (automatic in listOf(true, false)) {
            var now = 0L
            val rig = TeleOpTestRig(nanoTime = { now }, useMatchDefault = automatic, showDetails = false,
                shooterControls = ShooterControls(initialRpm = 3240.0))
            val outputs = DoubleArray(9)
            rig.motors.forEachIndexed { i, motor ->
                doAnswer { outputs[i] = it.getArgument(0); null }.`when`(motor).power = anyDouble()
            }
            doAnswer { outputs[8] = it.getArgument(0); null }.`when`(rig.servo).position = anyDouble()
            try {
                rig.start()
                // Only the last part of the manual shot reaches 3240 RPM.
                doAnswer { if (now in 3_700_000_000L..4_625_000_000L) 1512.0 else 0.0 }
                    .`when`(rig.motors[0]).velocity
                repeat(220) { i ->
                    now = i * 25_000_000L
                    rig.displayNanos = now
                    with(rig.op.gamepad1) {
                        left_stick_y = if (i < 34 || i >= 200) -.75f else 0f
                        left_stick_x = if (i in 5..19) .5f else 0f
                        right_stick_x = if (i in 12..18) -.25f else 0f
                        left_stick_button = i == 19 || i == 205
                        dpad_up = i in 15..18
                        dpad_down = i == 35
                        a = i in 31..33
                        b = i in 56..60
                        y = i in 48..185
                        left_bumper = i in 190..197
                        right_bumper = i in 22..40
                        right_trigger = if (i in 8..29 || i in 50..69) .625f else 0f
                        left_trigger = if (i in 42..44 || i == 194) .75f else 0f
                    }
                    rig.frame()
                    println("frame " + outputs.joinToString(" "))
                }
            } finally {
                rig.op.onStop()
                CommandManager.cancelAll()
            }
            println("frame " + outputs.joinToString(" "))
        }
    }
}
