package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.HoodControl
import org.firstinspires.ftc.teamcode.teleop.controls.PressEdge

/** Select a starting position before powering the hood. No shaft feedback is available. */
@TeleOp(name = "Hood Position Diagnostic", group = "Test")
class HoodDiagnosticTeleOp : OpMode() {
    private lateinit var hood: HoodControl
    private val apply = PressEdge()
    private val pad = ControlSnapshot()
    private var started = false

    override fun init() {
        hood = checkNotNull(HoodControl.find(hardwareMap)) { "Configure hood as a positional PWM servo" }
        showControls()
    }

    override fun start() {
        pad.capture(gamepad1)
        apply.sample(pad.a)
        hood.start(pad, preview = true)
        started = true
    }

    override fun loop() {
        if (!started) return
        pad.capture(gamepad1)
        hood.update(pad, apply = apply.sample(pad.a), release = pad.b)
        showControls()
    }

    private fun showControls() {
        telemetry.addData(if (hood.live) "Hood command" else "Hood preview (PWM off)", "%.2f", hood.position)
        telemetry.addLine("G1 D-pad left/right ±0.01 | LB/RB ±0.05 | X vertical")
        telemetry.addLine("A apply and adjust live | B release")
        telemetry.update()
    }

    override fun stop() {
        started = false
        if (::hood.isInitialized) hood.stop()
    }
}
