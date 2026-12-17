package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.teleop.commands.DriverControlCommand
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.ShooterControls
import org.firstinspires.ftc.teamcode.diagnostics.LoopTiming
import com.bylazar.field.PanelsField
import com.qualcomm.robotcore.util.RobotLog
import java.util.Locale
import org.firstinspires.ftc.robotcore.external.Telemetry
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage
import org.firstinspires.ftc.teamcode.vision.HiveCameraMount
import org.firstinspires.ftc.teamcode.vision.HiveTipState
import org.firstinspires.ftc.teamcode.vision.RobotPose
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.SnapVisionFrame
import org.firstinspires.ftc.teamcode.vision.VisionFieldPlot

/** Formats display rows from sampled inputs and cached controller state. */
internal class TeleOpDiagnostics {
    private var fieldPlot: VisionFieldPlot? = null
    private var timingRows: List<Pair<String, String>> = emptyList()

    fun initFieldPlot() {
        fieldPlot = VisionFieldPlot(PanelsField.field)
    }

    fun clearFieldPlot() {
        fieldPlot?.clear()
    }

    fun resetTimings() {
        timingRows = emptyList()
    }

    fun addLoopInterval(telemetry: Telemetry, loopTiming: LoopTiming) {
        telemetry.addData("Loop interval (ms)", "%.2f", loopTiming.intervalMs)
    }

    fun addDriveRows(
        telemetry: Telemetry,
        location: Pose,
        driveEncoderDeltas: IntArray,
        driver: DriverControlCommand
    ) {
        telemetry.addData("Drive encoder change since last display (ticks)", "FL %d, FR %d, BL %d, BR %d",
            driveEncoderDeltas[0], driveEncoderDeltas[1], driveEncoderDeltas[2], driveEncoderDeltas[3])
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
        telemetry.addData("Field legend", "Odometry cyan | Limelight magenta | Fused green")
        fun poseRow(label: String, pose: RobotPose?) {
            if (pose == null) {
                telemetry.addData(label, "Unavailable")
            } else {
                telemetry.addData(label, "x %.1f in, y %.1f in, heading %.1f deg",
                    pose.xMeters / .0254, pose.yMeters / .0254, Math.toDegrees(pose.headingRadians))
            }
        }
        val packet = hiveVisionFrame.packet
        poseRow("Odometry field pose", odometryFieldPose)
        poseRow("Limelight robot pose", packet?.robot)
        poseRow("Fused field pose", fusedFieldPose)
        telemetry.addData("Vision camera offsets",
            if (HiveCameraMount.configured) "Measured" else "NOMINAL zero XY; measure in HiveCameraMount")
        telemetry.addData("Vision capture clock uncertainty (ms)", hiveVisionFrame.uncertaintyMillis ?: "Not synchronized")
        val captureAge = hiveVisionFrame.captureMillis?.let { SnapScriptBridge.monotonicMillis() - it }
        telemetry.addData("Vision capture age estimate (ms)", captureAge ?: "Not synchronized")
        packet?.camera?.let {
            telemetry.addData("Limelight camera XYZ (in)", "%.1f / %.1f / %.1f", it.x / .0254, it.y / .0254, it.z / .0254)
        }
        telemetry.addData("Red HIVE CAD delta (deg)", packet?.redAngle?.let(Math::toDegrees) ?: "Not visible")
        telemetry.addData("Blue HIVE CAD delta (deg)", packet?.blueAngle?.let(Math::toDegrees) ?: "Not visible")
        telemetry.addData("Red HIVE direction", HiveTipState.classify(true, packet?.redAngle))
        telemetry.addData("Blue HIVE direction", HiveTipState.classify(false, packet?.blueAngle))
    }

    fun addDetailedOverview(
        telemetry: Telemetry,
        shooter: ShooterSubsystem,
        loopTiming: LoopTiming,
        holdingPosition: Boolean,
        currentIntakePower: Double,
        intakeAssistEnabled: Boolean
    ) {
        telemetry.addData("LQR interval (ms)", "%.2f", shooter.lqrIntervalMs)
        telemetry.addData("LQR frequency (Hz)", "%.1f", shooter.lqrFrequencyHz)
        addLoopInterval(telemetry, loopTiming)
        telemetry.addData("Loop frequency (Hz)", "%.1f", loopTiming.frequencyHz)
        telemetry.addData("Detailed logging (G1 right-stick click)", "On")
        telemetry.addData("Shooting position hold", holdingPosition)
        telemetry.addData("Intake Power", currentIntakePower)
        telemetry.addData("Drive intake assist (G1 left-stick click)", intakeAssistEnabled)
    }

    fun addShooterRows(
        telemetry: Telemetry,
        shooter: ShooterSubsystem,
        shooterControls: ShooterControls,
        currentShooterPower: Double,
        g1: ControlSnapshot,
        g2: ControlSnapshot
    ) {
        telemetry.addData("Shooter flywheel 1 RPM", "%.0f", shooter.measuredRpm1)
        telemetry.addData("Shooter flywheel 2 RPM", "%.0f", shooter.measuredRpm2)
        val selectedVelocityTarget = shooterControls.velocityTargetRpm
        if (selectedVelocityTarget != null) {
            telemetry.addData("LQR target RPM", "%.0f", selectedVelocityTarget)
        } else {
            telemetry.addData("LQR target RPM", "Manual mode: no RPM target")
        }
        telemetry.addData("LQR shooting active", selectedVelocityTarget != null && currentShooterPower > 0.0)
        telemetry.addData("LQR commanded RPM", "%.0f", shooter.targetRpm)
        telemetry.addData("LQR model and cost tolerances", shooter.lqrModelRead)
        telemetry.addData("LQR feedback gain (V/RPM)", shooter.lqrFeedbackGain)
        telemetry.addData("LQR requested voltage (V)", shooter.lqrRequestedVolts)
        telemetry.addData("LQR feedback", "Flywheel 1 RPM (shared motor power)")
        telemetry.addData("Shooter preset (G1/G2 up/down)", "%.3f", shooterControls.preset)
        telemetry.addData("Shooter mode (hold G1 Y for manual)", shooterControls.mode)
        telemetry.addData("Shooter speed state", shooter.speedStatus)
        telemetry.addData("D-pad seen (up/down)", "%s / %s", g1.dpad_up || g2.dpad_up, g1.dpad_down || g2.dpad_down)
        telemetry.addData("Shooter requested fraction", "%.2f", currentShooterPower)
        telemetry.addData("Shooter motor power 1 / 2", "%.2f / %.2f", shooter.flywheelPower1, shooter.flywheelPower2)
        telemetry.addData("Manual blocker (G1/G2 B)", g1.b || g2.b)
        telemetry.addData("Blocker open", shooter.blockerOpen)
        telemetry.addData("Flywheel 1 within 1 percent of target", shooter.atSpeed)
        telemetry.addData("Automatic feed ready", shooter.feedReady)
        telemetry.addData("Feed readiness", shooter.feedReadiness)
        telemetry.addData("Blocker status", shooter.blockerStatus)
        telemetry.addData("Blocker commanded position", "%.2f", shooter.blockerCommandedPosition)
        telemetry.addData("Shooter preset reference RPM", "%.0f", ShooterSubsystem.MAX_MOTOR_RPM)
        telemetry.addData("RPM configuration valid", shooter.rpmConfigurationValid)
        telemetry.addData("Flywheel 1 conversion ticks/rev", ShooterSubsystem.SHOOTER_ENCODER_TICKS_PER_REV)
        telemetry.addData("Raw ticks/s 1 / 2", "%.0f / %.0f",
            shooter.measuredTicksPerSecond1, shooter.measuredTicksPerSecond2)
        telemetry.addData("Encoder position ticks 1 / 2", "%d / %d",
            shooter.encoderPosition1, shooter.encoderPosition2)
        telemetry.addData("LQR target ticks/s 1 / 2", "%.0f / %.0f",
            shooter.targetTicksPerSecond1, shooter.targetTicksPerSecond2)
        telemetry.addData("Motor config ticks/rev 1 / 2", "%.0f / %.0f",
            shooter.configuredTicksPerRev1, shooter.configuredTicksPerRev2)
        telemetry.addData("Motor config max ticks/s 1 / 2", "%.0f / %.0f",
            shooter.configuredMaxTicksPerSecond1, shooter.configuredMaxTicksPerSecond2)
    }

    fun addTimingRows(telemetry: Telemetry, profiler: LoopProfiler) {
        profiler.measure(LoopStage.TIMING_REPORT) {
            profiler.snapshotIfDue()?.let { samples ->
                val byStage = samples.associateBy { it.stage }
                timingRows = LoopStage.entries.map { stage ->
                    val sample = byStage[stage]
                    "Timing: ${stage.label}" to if (sample == null) "not called in this window" else
                        String.format(Locale.US, "avg=%.3f ms max=%.3f ms n=%d",
                            sample.averageMs, sample.maxMs, sample.calls)
                }
                RobotLog.ii("BioBuzzLoop", timingRows.joinToString("; ") { "${it.first}: ${it.second}" })
            }
            // Reuse formatted strings between reports. Totals include their child stages.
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
