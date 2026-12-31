package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import org.firstinspires.ftc.teamcode.hardware.TurretHardware
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.firstinspires.ftc.teamcode.teleop.controls.TurretCalibration
import org.firstinspires.ftc.teamcode.teleop.controls.readTurretCalibration

/** Each bumper press advances one step. No command until the first deliberate input. */
internal class TurretDiagnosticControl(private val calibration: TurretCalibration) {
    private var previousJog = 0
    var degrees: Double? = null
        private set

    fun update(center: Boolean, jog: Int, target: Double?): Double? {
        val step = jog != 0 && previousJog == 0
        previousJog = jog
        if (!calibration.valid) return null
        degrees = when {
            center -> 0.0
            target != null -> target
            step -> (degrees ?: 0.0) + jog * 5.0
            else -> degrees
        }?.coerceIn(calibration.minDegrees, calibration.maxDegrees)
        return degrees?.let(calibration::position)
    }
}

@TeleOp(name = "Turret Position Diagnostic", group = "Test")
class TurretDiagnosticTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val turret = TurretHardware.find(hardwareMap)
        val calibration = readTurretCalibration()
        val leftSign = Tuning.turretLeftSign
        val rightSign = Tuning.turretRightSign
        if (turret == null || !calibration.valid || !TurretHardware.validSigns(leftSign, rightSign)) {
            telemetry.addLine("Check turretLeft and turretRight positional servos, signs and travel settings.")
            telemetry.update()
            waitForStart()
            return
        }
        val control = TurretDiagnosticControl(calibration)
        try {
            turret.stop()
            telemetry.addLine("X commands center. Bumpers step 5°, D-pad commands ±15°.")
            telemetry.update()
            waitForStart()
            val refresh = TelemetryRefresh()
            while (opModeIsActive()) {
                val jog = (if (gamepad1.right_bumper) 1 else 0) - (if (gamepad1.left_bumper) 1 else 0)
                val target = when {
                    gamepad1.dpad_left -> 15.0
                    gamepad1.dpad_right -> -15.0
                    else -> null
                }
                val position = control.update(gamepad1.x, jog, target)
                turret.write(position, leftSign, rightSign)
                if (refresh.isDue()) {
                    telemetry.addData("Commanded degrees / position", "%s / %s", control.degrees, position)
                    telemetry.addLine("X center | Bumpers step 5° | D-pad ±15°")
                    telemetry.update()
                }
                idle()
            }
        } finally {
            turret.stop()
        }
    }
}
