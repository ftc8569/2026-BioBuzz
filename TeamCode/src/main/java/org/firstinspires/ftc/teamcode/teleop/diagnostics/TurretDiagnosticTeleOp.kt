package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.hardware.outputWrites
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.firstinspires.ftc.teamcode.teleop.controls.TurretCalibration
import org.firstinspires.ftc.teamcode.teleop.controls.TurretControl
import org.firstinspires.ftc.teamcode.teleop.controls.readTurretCalibration

/** A held jog expires even if the operator switches direction without releasing. */
internal class TurretDiagnosticControl {
    private var nowMs = 0L
    private val control = TurretControl { nowMs }
    private var previousCenter = false
    private var jogging = false
    private var jogStartedMs = 0L
    val faulted: Boolean get() = control.faulted

    fun angle(ticks: Int, calibration: TurretCalibration) = control.angle(ticks, calibration)

    fun update(ticks: Int, calibration: TurretCalibration, now: Long, center: Boolean, jog: Int, target: Double?): Double {
        nowMs = now
        if (center && !previousCenter) control.center(ticks)
        previousCenter = center
        if (jog == 0) {
            jogging = false
            return control.track(ticks, target, calibration).coerceIn(-0.16, 0.16)
        }
        if (!jogging) jogStartedMs = now
        jogging = true
        return if (now - jogStartedMs < 250) control.jog(ticks, jog, calibration) else 0.0
    }
}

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
        val control = TurretDiagnosticControl()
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
                val jog = (if (gamepad1.right_bumper) 1 else 0) - (if (gamepad1.left_bumper) 1 else 0)
                val target = when {
                    gamepad1.dpad_left -> 15.0
                    gamepad1.dpad_right -> -15.0
                    else -> null
                }
                val power = control.update(turret.ticks, calibration, System.nanoTime() / 1_000_000, gamepad1.x, jog, target)
                turret.write(power, Tuning.turretLeftSign, Tuning.turretRightSign)
                if (refresh.isDue()) {
                    telemetry.addData("Encoder ticks / degrees", "%d / %s", turret.ticks, control.angle(turret.ticks, calibration))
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
