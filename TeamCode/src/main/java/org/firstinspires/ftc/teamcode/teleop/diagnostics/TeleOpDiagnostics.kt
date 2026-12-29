package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.teleop.commands.DriverControlCommand
import org.firstinspires.ftc.teamcode.teleop.controls.ShooterControls
import com.bylazar.field.PanelsField
import com.qualcomm.robotcore.util.RobotLog
import kotlin.math.roundToLong
import org.firstinspires.ftc.robotcore.external.Telemetry
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapVisionFrame
import org.firstinspires.ftc.teamcode.vision.VisionFieldPlot
import org.firstinspires.ftc.teamcode.hardware.PollenSensors
import org.firstinspires.ftc.teamcode.hardware.AsyncSdkReads

/** Formats display rows from sampled inputs and cached controller state. */
internal class TeleOpDiagnostics {
    private var fieldPlot: VisionFieldPlot? = null
    private val timingRows = ArrayList<Pair<String, String>>(LoopStage.entries.size)
    private val timingLabels = LoopStage.entries.map { "Timing: ${it.label}" }

    fun initFieldPlot() {
        fieldPlot = VisionFieldPlot(PanelsField.field, maxSamples = 45) // Nine seconds at 5 Hz.
    }

    fun clearFieldPlot() {
        fieldPlot?.clear()
    }

    fun resetTimings() {
        timingRows.clear()
    }

    fun addPollenSlots(telemetry: Telemetry, sensors: PollenSensors) {
        PollenSlotTelemetry.addRows(telemetry, sensors)
    }

    fun addDriveRows(
        telemetry: Telemetry,
        location: Pose,
        driveEncoderDeltas: IntArray,
        driver: DriverControlCommand
    ) {
        telemetry.addData("Drive encoder change since last display (ticks)", "FR %d, BL %d, BR %d",
            driveEncoderDeltas[1], driveEncoderDeltas[2], driveEncoderDeltas[3])
        telemetry.addData("Robot X (in)", location.x())
        telemetry.addData("Robot Y (in)", location.y())
        telemetry.addData("Robot Heading (rad)", location.heading())
        telemetry.addData("Blue Hive Heading (rad)", driver.savedHiveHeading ?: "Press G1 X to save hive, then G2 Y to aim")
        telemetry.addData("Turning to Blue Hive", if (driver.rotatingToSavedHive) "Yes (right stick cancels)" else "No")
        telemetry.addData("HIVE tracking (G1 D-pad right)", driver.hiveAutoAim.enabled)
        telemetry.addData("HIVE target (G1 D-pad left)", driver.hiveAutoAim.color)
        telemetry.addData("HIVE aim", driver.hiveAimRequest.status)
        driver.headingError?.let { telemetry.addData("Heading Error (rad)", it) }
    }

    fun addVisionRows(
        telemetry: Telemetry,
        hiveVisionFrame: SnapVisionFrame,
        odometryFieldPose: RobotPose,
        fusedFieldPose: RobotPose
    ) {
        telemetry.addData("Vision status", hiveVisionFrame.status)
        telemetry.addData("Field poses (in, deg)", "Odom %.1f/%.1f/%.1f | Fused %.1f/%.1f/%.1f",
            odometryFieldPose.xMeters / .0254, odometryFieldPose.yMeters / .0254,
            Math.toDegrees(odometryFieldPose.headingRadians), fusedFieldPose.xMeters / .0254,
            fusedFieldPose.yMeters / .0254, Math.toDegrees(fusedFieldPose.headingRadians))
    }

    fun addDetailedOverview(
        telemetry: Telemetry,
        holdingPosition: Boolean,
        currentIntakePower: Double,
        intakeAssistEnabled: Boolean
    ) {
        telemetry.addData("Detailed logging (G1 right-stick click)", "On")
        telemetry.addData("Shooting position hold", holdingPosition)
        telemetry.addData("Intake Power", currentIntakePower)
        telemetry.addData("Drive intake assist (G1 left-stick click)", intakeAssistEnabled)
    }

    fun addShooterRows(
        telemetry: Telemetry,
        shooter: ShooterSubsystem,
        shooterControls: ShooterControls
    ) {
        telemetry.addData("Shooter flywheel 1 RPM (driveFL)", "%.0f", shooter.measuredRpm1)
        telemetry.addData("Shooter flywheel 2 RPM", "%.0f", shooter.measuredRpm2)
        telemetry.addData("Shooter preset (G1/G2 up/down)", "%.3f", shooterControls.preset)
        telemetry.addData("Shooter target RPM", "%.0f", shooter.targetRpm)
        telemetry.addData("LQR requested voltage (V)", shooter.lqrRequestedVolts)
        telemetry.addData("LQR feedback gain (V/RPM)", shooter.lqrFeedbackGain)
        telemetry.addData("LQR model and cost tolerances", shooter.lqrModelRead)
        telemetry.addData("LQR interval (ms) / frequency (Hz)", "%.2f / %.1f", shooter.lqrIntervalMs, shooter.lqrFrequencyHz)
        telemetry.addData("Flywheel power / trim (V)", "%.3f / %.2f", shooter.flywheelPower1, shooter.trimVolts)
        telemetry.addData("Shooter mode", shooterControls.mode)
        telemetry.addData("Feed readiness", shooter.feedReadiness)
        telemetry.addData("Blocker status", shooter.blockerStatus)
    }

    // Avoid a Formatter and four floating-point conversions per stage on the loop thread.
    private fun StringBuilder.millis(value: Double) {
        val micros = (value * 1000).roundToLong()
        append(micros / 1000).append('.')
        val fraction = micros % 1000
        if (fraction < 100) append('0')
        if (fraction < 10) append('0')
        append(fraction).append(" ms")
    }

    fun addTimingRows(telemetry: Telemetry, profiler: LoopProfiler, detailed: Boolean, reader: AsyncSdkReads?) {
        profiler.measure(LoopStage.TIMING_REPORT) {
            profiler.snapshotIfDue(includeStages = detailed)?.let { samples ->
                timingRows.clear()
                samples.mapTo(timingRows) { sample ->
                    timingLabels[sample.stage.ordinal] to
                        buildString(96) {
                            append("avg=").millis(sample.averageMs)
                            append(" p95=").millis(sample.p95Ms)
                            append(" p99=").millis(sample.p99Ms)
                            append(" max=").millis(sample.maxMs)
                            append(" n=").append(sample.calls).append(" (tail n=").append(sample.percentileCalls).append(')')
                        }
                }
                if (reader != null) RobotLog.ii("BioBuzzSdk", reader.summary() + " " + timingRows.firstOrNull()?.second)
                if (detailed && timingRows.isNotEmpty()) {
                    RobotLog.ii("BioBuzzLoop", timingRows.joinToString("; ") { "${it.first}: ${it.second}" })
                }
            }
            for ((label, value) in timingRows) telemetry.addData(label, value)
        }
    }

    fun drawField(
        profiler: LoopProfiler,
        odometryFieldPose: RobotPose,
        hiveVisionFrame: SnapVisionFrame,
        fusedFieldPose: RobotPose
    ) {
        fieldPlot?.let {
            profiler.measure(LoopStage.FIELD_PLOT) { it.draw(odometryFieldPose, hiveVisionFrame, fusedFieldPose) }
        }
    }
}
