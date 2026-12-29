package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.teleop.controls.readTurretCalibration
import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.hardware.outputWrites
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.firstinspires.ftc.teamcode.teleop.controls.TurretControl

@TeleOp(name = "Turret Encoder and Jog Diagnostic", group = "Test")
class TurretDiagnosticTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val turret = TurretHardware.find(hardwareMap)
        if (turret == null) {
            telemetry.addLine("Configure turretLeft and turretRight as CR servos and connect the encoder to intake1.")
            telemetry.update()
            waitForStart()
            return
        }
        val hubs = HubBulkCaching()
        val control = TurretControl()
        var previousCenter = false
        var jogStartedMs: Long? = null
        try {
            turret.stop()
            hubs.enableManual(hardwareMap.getAll(LynxModule::class.java))
            telemetry.addLine("Center by hand. Start, tap X to record center. Bumpers jog, or D-pad tracks ±15°.")
            telemetry.update()
            waitForStart()
            val refresh = TelemetryRefresh()
            while (opModeIsActive()) {
                hubs.clear()
                turret.sample()
                val calibration = readTurretCalibration()
                if (gamepad1.x && !previousCenter) control.center(turret.ticks)
                previousCenter = gamepad1.x
                val jog = (if (gamepad1.right_bumper) 1 else 0) - (if (gamepad1.left_bumper) 1 else 0)
                val angle = control.angle(turret.ticks, calibration)
                val nowMs = System.nanoTime() / 1_000_000
                val power = if (jog != 0) {
                    val started = jogStartedMs ?: nowMs.also { jogStartedMs = it }
                    if (nowMs - started < 250) control.jog(turret.ticks, jog, calibration) else 0.0
                } else {
                    jogStartedMs = null
                    val target = when {
                        gamepad1.dpad_left -> 15.0
                        gamepad1.dpad_right -> -15.0
                        else -> null
                    }
                    control.track(turret.ticks, target, calibration).coerceIn(-0.16, 0.16)
                }
                turret.write(power, Tuning.turretLeftSign, Tuning.turretRightSign)
                if (refresh.isDue()) {
                    telemetry.addData("Encoder ticks / degrees", "%d / %s", turret.ticks, angle)
                    telemetry.addData("Turret power / fault", "%.2f / %s", power, control.faulted)
                    telemetry.addLine("X center | Calibrated bumpers jog (250 ms max) | D-pad tracks ±15°")
                    telemetry.update()
                }
                idle()
            }
        } finally {
            outputWrites(true, 2) { if (it == 0) turret.stop() else hubs.restore() }
        }
    }
}
