package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.subsystems.readFlywheelLqrConfig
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
    val model = readFlywheelLqrConfig()
    if (!target.isFinite() || target !in 100.0..ShooterSubsystem.MAX_MOTOR_RPM ||
        !duration.isFinite() || duration !in 0.1..10.0 || !trim.isFinite() || trim < 0.0 ||
        model.kV <= 0.0 || !model.kV.isFinite() || model.kA <= 0.0 || !model.kA.isFinite() ||
        model.rpmTolerance <= 0.0 || !model.rpmTolerance.isFinite() ||
        model.voltageTolerance <= 0.0 || !model.voltageTolerance.isFinite()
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
        var capture: FlywheelTrialCapture? = null
        var pendingExport: Future<File>? = null
        var trialStatus = "Ready"
        var opModeEnd = FlywheelTrialEnd.OPMODE_STOP

        fun exportTrial(end: FlywheelTrialEnd) {
            val finished = capture ?: return
            val stopped = System.nanoTime()
            capture = null
            shooter.diagnosticModel = null
            trialStatus = "$end. Writing capture."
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
                if (gamepad2.y) shooter.confirmBlockerClosed()
                telemetry.addData("Blocker reference", if (shooter.blockerReferenced) "Closed confirmed"
                    else BLOCKER_REFERENCE_PROMPT)
                telemetry.update()
                idle()
            }
            if (isStopRequested) return
            shooter.startBlockerControl()
            val refresh = TelemetryRefresh()
            var previousHold = gamepad1.right_bumper
            while (opModeIsActive()) {
                val hold = gamepad1.right_bumper
                val cancel = gamepad1.a
                val export = pendingExport
                if (export != null && export.isDone) {
                    trialStatus = try {
                        "Saved ${export.get().name}"
                    } catch (failure: Exception) {
                        "Capture write failed: ${failure.cause?.message ?: failure.message}"
                    }
                    pendingExport = null
                }
                hubs.clear()
                shooter.beginFrame(includeDiagnostics = false)
                val now = System.nanoTime()
                if (hold && !previousHold && !cancel && capture == null && pendingExport == null) {
                    val settings = readFlywheelTrialSettings()
                    when {
                        !shooter.blockerClosedIssued -> trialStatus = "Wait for confirmed blocker to close"
                        settings == null || !shooter.measuredRpm1.isFinite() ->
                            trialStatus = "Invalid trial settings or flywheel 1 feedback"
                        shooter.measuredRpm1 > settings.targetRpm * 0.01 ->
                            trialStatus = "Wait for flywheel 1 to coast, then press RB again"
                        else -> {
                            shooter.diagnosticModel = settings.model
                            shooter.trimGain = settings.trimGain
                            capture = FlywheelTrialCapture(settings, now)
                            trialStatus = "Capturing"
                        }
                    }
                }
                previousHold = hold
                val active = capture
                val end = when {
                    active == null -> null
                    cancel -> FlywheelTrialEnd.CANCELED
                    !hold -> FlywheelTrialEnd.RELEASED
                    !shooter.measuredRpm1.isFinite() -> FlywheelTrialEnd.FAILED
                    active.full -> FlywheelTrialEnd.BUFFER_FULL
                    active.elapsedSeconds(now) >= active.settings.durationSeconds -> FlywheelTrialEnd.COMPLETED
                    else -> null
                }
                if (active != null && end == null) {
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
                    telemetry.addData("Trial", trialStatus)
                    telemetry.addData("Setpoint RPM", capture?.settings?.targetRpm ?: FlywheelTrialTuning.targetRpm)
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
