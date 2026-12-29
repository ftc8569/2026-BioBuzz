package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.hardware.outputWrites
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem

@TeleOp(name = "Intake and Pollen Diagnostic", group = "Test")
class IntakePollenDiagnosticTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val hubs = HubBulkCaching()
        val intake = IntakeSubsystem(hardwareMap)
        try {
            val sensors = PollenSensors(hardwareMap)
            hubs.enableManual(hardwareMap.getAll(LynxModule::class.java))
            intake.enablePhasedIo()
            telemetry.addLine("Start to read beams. Hold RB to collect or LB to reverse at low power.")
            telemetry.update()
            waitForStart()
            val refresh = TelemetryRefresh()
            while (opModeIsActive()) {
                hubs.clear()
                sensors.sample(System.nanoTime() / 1_000_000)
                val power = when {
                    gamepad1.right_bumper == gamepad1.left_bumper -> 0.0
                    gamepad1.right_bumper -> 0.20
                    else -> -0.20
                }
                intake.setPower(power)
                intake.commitOutputs()
                if (refresh.isDue()) {
                    for (i in 0..3) {
                        telemetry.addData("pollen${i + 1}", "raw=%s stable=%s", sensors.rawBlocked(i), sensors.occupied(i))
                    }
                    PollenSlotTelemetry.addRows(telemetry, (0..3).map(sensors::occupied))
                    telemetry.addData("Occupied / full", "%d / %s", sensors.occupied, sensors.full)
                    telemetry.update()
                }
                idle()
            }
        } finally {
            outputWrites(true, 2) { if (it == 0) intake.forceStop() else hubs.restore() }
        }
    }
}
