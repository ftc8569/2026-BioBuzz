package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.subsystems.flywheelConfigForTarget
import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.hardware.BLOCKER_REFERENCE_PROMPT
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.RobotLog
import dev.frozenmilk.sinister.loading.Pinned
import java.io.File
import java.util.concurrent.Executors
import java.util.concurrent.Future
import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.outputWrites
import org.firstinspires.ftc.teamcode.subsystems.ShooterLqrTuning
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning

@Configurable @Pinned
class FlywheelTrialTuning {
    @Pinned
    companion object {
        @JvmField @Volatile var targetRpm = 3240.0
        @JvmField @Volatile var durationSeconds = 6.0
    }
}

private fun readFlywheelTrialSettings(): FlywheelTrialSettings? {
    val target = FlywheelTrialTuning.targetRpm
    val duration = FlywheelTrialTuning.durationSeconds
    val trim = MatchTeleOpTuning.flywheelTrimGain
    val model = flywheelConfigForTarget(target)
    if (!target.isFinite() || target !in 100.0..ShooterSubsystem.MAX_MOTOR_RPM ||
        !duration.isFinite() || duration !in 0.1..10.0 || !trim.isFinite() || trim < 0.0 ||
        !model.valid
    ) return null
    return FlywheelTrialSettings(target, duration, model, trim)
}

@TeleOp(name = "Flywheel RPM Hold Diagnostic", group = "Test")
class FlywheelLqrDiagnosticTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val shooter = ShooterSubsystem(hardwareMap)
        val hubs = HubBulkCaching()
        val destination = File(hardwareMap.appContext.filesDir, "flywheel-trials")
        val exporter = Executors.newSingleThreadExecutor()
        var trial: FlywheelTrialState? = null
        var pendingExport: Future<File>? = null
        var opModeEnd = FlywheelTrialEnd.OPMODE_STOP

        fun exportTrial(end: FlywheelTrialEnd) {
            val finished = trial?.finish(end) ?: return
            val stopped = System.nanoTime()
            shooter.diagnosticModel = null
            pendingExport = exporter.submit<File> {
                try {
                    finished.export(destination, end, stopped)
                } catch (failure: Exception) {
                    RobotLog.ee("FlywheelTrial", failure, "Capture write failed")
                    throw failure
                }
            }
        }

        try {
            telemetry = JoinedTelemetry(telemetry, PanelsTelemetry.ftcTelemetry)
            shooter.enablePhasedIo()
            shooter.permitBlocker(false)
            shooter.startVoltagePolling()
            hubs.enableManual(hardwareMap.getAll(LynxModule::class.java))
            telemetry.addLine("Clear the flywheels. Hold RB to capture a trial. Release RB or press A to stop.")
            telemetry.update()
            while (opModeInInit()) {
                shooter.sampleBlockerReference(gamepad2.y)
                telemetry.addData("Blocker reference", if (shooter.blockerReferenced) "Closed confirmed"
                    else BLOCKER_REFERENCE_PROMPT)
                telemetry.update()
                idle()
            }
            if (isStopRequested) return
            shooter.startBlockerControl()
            val refresh = TelemetryRefresh()
            val state = FlywheelTrialState(gamepad1.right_bumper, ::readFlywheelTrialSettings)
            trial = state
            while (opModeIsActive()) {
                val hold = gamepad1.right_bumper
                val cancel = gamepad1.a
                val export = pendingExport
                if (export != null && export.isDone) {
                    val message = try {
                        "Saved ${export.get().name}"
                    } catch (failure: Exception) {
                        "Capture write failed: ${failure.cause?.message ?: failure.message}"
                    }
                    state.exportFinished(message)
                    pendingExport = null
                }
                hubs.clear()
                shooter.beginFrame(includeDiagnostics = false)
                val now = System.nanoTime()
                val end = state.update(now, hold, cancel, shooter.blockerClosedIssued, shooter.measuredRpm1)
                val active = state.capture
                if (active != null && end == null) {
                    shooter.diagnosticModel = active.settings.model
                    shooter.trimGain = active.settings.trimGain
                    val target = active.settings.targetRpm
                    shooter.updateDiagnosticShot(target)
                    shooter.commitOutputs()
                    val sample = shooter.frameBatterySample
                    active.append(
                        now, shooter.measuredRpm1, shooter.flywheelPower1, sample.volts, sample.valid,
                        shooter.lqrRequestedVolts, shooter.trimVolts,
                        if (shooter.lqrIntervalMs > 0.0) shooter.lqrIntervalMs / 1000.0
                        else ShooterLqrTuning.NOMINAL_PERIOD_SECONDS
                    )
                } else {
                    shooter.setFlywheelPower(0.0)
                    shooter.commitOutputs()
                    if (end != null) exportTrial(end)
                }
                if (refresh.isDue()) {
                    telemetry.addData("Trial", state.status)
                    telemetry.addData("Setpoint RPM", state.capture?.settings?.targetRpm ?: FlywheelTrialTuning.targetRpm)
                    telemetry.addData("Measured flywheel 1 RPM", shooter.measuredRpm1)
                    telemetry.addData("LQR requested volts", shooter.lqrRequestedVolts)
                    telemetry.addData("Applied volts", shooter.appliedFlywheelVolts)
                    telemetry.addData("Voltage trim", shooter.trimVolts)
                    telemetry.addData("At speed", shooter.atSpeed)
                    telemetry.addData("Control interval (ms)", shooter.lqrIntervalMs)
                    telemetry.update()
                }
                idle()
            }
        } catch (failure: RuntimeException) {
            opModeEnd = FlywheelTrialEnd.FAILED
            throw failure
        } finally {
            shooter.cancelBlockerMotion()
            try {
                outputWrites(true, 4) {
                    when (it) {
                        0 -> shooter.forceStop()
                        1 -> exportTrial(opModeEnd)
                        2 -> shooter.stopVoltagePolling()
                        else -> hubs.restore()
                    }
                }
            } finally {
                exporter.shutdown()
            }
        }
    }
}
