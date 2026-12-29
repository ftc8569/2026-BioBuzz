package org.firstinspires.ftc.teamcode.teleop.commands

import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.commands.FeedControls
import org.firstinspires.ftc.teamcode.commands.BlockerFeedDelay
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.teleop.controls.ControlSnapshot
import org.firstinspires.ftc.teamcode.teleop.controls.DriveIntakeControls
import org.firstinspires.ftc.teamcode.teleop.controls.ShooterControls
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ControlMode
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.firstinspires.ftc.teamcode.diagnostics.LoopStage

/** Applies the driver's shot, blocker and intake requests to the buffered subsystem outputs. */
internal class ShooterIntakeCommand(
    private val shooter: ShooterSubsystem,
    private val intake: IntakeSubsystem,
    private val drive: DriveSubsystem,
    private val profiler: LoopProfiler,
    private val automaticMatch: AutomaticMatchControl?,
    nanoTime: () -> Long,
    private val autoDogIntake: () -> Boolean
) : Command() {
    private val blockerFeedDelay = BlockerFeedDelay(useCommittedState = true, nanoTime = nanoTime)
    private val driveIntakeControls = DriveIntakeControls()
    private var g1 = ControlSnapshot()
    private var g2 = ControlSnapshot()

    val shooterControls = ShooterControls()
    private var shooterPower = 0.0
    var intakePower = 0.0
        private set
    val intakeAssistEnabled: Boolean get() = automaticMatch == null && driveIntakeControls.enabled
    val needsVelocityFeedback: Boolean get() = shooterPower > 0.0 && shooterControls.mode == ControlMode.VELOCITY_LQR

    init {
        named("Shooter and intake control")
        requires(shooter, intake)
    }

    /** Resolve the shooting mode before bulk I/O so LQR gets fresh feedback on its first frame. */
    fun sampleControls(g1: ControlSnapshot, g2: ControlSnapshot) {
        this.g1 = g1
        this.g2 = g2
        shooterControls.update(automaticMatch == null && g1.y, g1.dpad_up || g2.dpad_up, g1.dpad_down || g2.dpad_down)
        shooterPower = if (automaticMatch != null && (g1.a || automaticMatch.dryAim)) 0.0
            else shooterControls.requestedPower(automaticMatch == null && g1.left_bumper, g1.right_bumper)
    }

    override val isDone: Boolean get() = false

    override fun update() = profiler.measure(LoopStage.MECHANISMS_TOTAL) {
        if (automaticMatch == null) driveIntakeControls.update(g1.left_stick_button)
        val shooterMode = shooterControls.mode
        profiler.measure(LoopStage.SHOOTER_CONTROL) {
            shooter.setControlMode(shooterMode)
            if (shooterPower > 0.0) {
                shooter.updateShot(shooterPower, shooterMode)
            } else {
                shooter.setFlywheelPower(shooterPower)
            }
        }
        val chasing = autoDogIntake()
        intakePower = if (automaticMatch != null) {
            val requested = automaticMatch.update(
                g1, g2, g1.right_bumper && !g1.a, shooter.targetRpm, shooter.atSpeed,
                blockerFeedDelay.remainingSeconds(), shooter.blockerClosedIssued
            )
            shooter.permitBlocker(automaticMatch.feed)
            allowedIntakePower(requested, chasing, waitForClose = true)
        } else chassisIntake(shooterMode, chasing)
        intake.setPower(intakePower)
    }

    private fun chassisIntake(shooterMode: ControlMode, chasing: Boolean): Double {
        val manualBlockerOpen = g1.b || g2.b
        shooter.setManualBlockerOpen(manualBlockerOpen)
        val manualIntakePower = when {
            g1.right_trigger > 0.05 -> g1.right_trigger.toDouble()
            g1.left_trigger > 0.05 -> -g1.left_trigger.toDouble()
            else -> 0.0
        }

        val requestedIntakePower = FeedControls.intakePower(
            stop = g1.a,
            manualPower = manualIntakePower,
            shooterPower = shooterPower,
            preset = 1.0,
            mode = shooterMode,
            feedReady = shooter.feedReady,
            manualBlockerOpen = manualBlockerOpen,
            minimumPower = driveIntakeControls.minimumPower(drive.commandedPowerMagnitude)
        )
        val collectingDuringSpinup = !g1.a && shooterPower > 0.0 &&
            !shooter.blockerOpen && manualIntakePower > 0.0
        val requested = if (collectingDuringSpinup) manualIntakePower else requestedIntakePower
        return allowedIntakePower(requested, chasing, waitForClose = collectingDuringSpinup || chasing)
    }

    private fun allowedIntakePower(requested: Double, chasing: Boolean, waitForClose: Boolean): Double {
        // Manual collection, reverse, cancellation and shot timing take precedence over Auto Dog.
        val power = if (requested == 0.0 && !g1.a && chasing) AutoDogTuning.intakePower else requested
        val atTarget = if (shooter.blockerOpen) shooter.blockerOpenIssued
            else !shooter.blockerReferenced || shooter.blockerClosedIssued
        val allowed = if (power <= 0.0 || atTarget) power else 0.0
        return blockerFeedDelay.apply(allowed, shooter.blockerOpen, waitForClose)
    }

    fun recordBlockerCommit() {
        if (!shooter.blockerReferenced) return
        blockerFeedDelay.recordBlockerCommit(
            when {
                shooter.blockerOpenIssued -> true
                shooter.blockerClosedIssued -> false
                else -> null
            }
        )
    }

    override fun stop(interrupted: Boolean) {
        if (automaticMatch != null) shooter.permitBlocker(false)
        shooter.setManualBlockerOpen(false)
        shooter.setFlywheelPower(0.0)
        intake.setPower(0.0)
    }
}
