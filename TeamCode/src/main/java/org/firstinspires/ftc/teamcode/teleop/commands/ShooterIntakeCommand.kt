package org.firstinspires.ftc.teamcode.teleop.commands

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
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning

/** Applies the driver's shot, blocker and intake requests to the buffered subsystem outputs. */
internal class ShooterIntakeCommand(
    private val shooter: ShooterSubsystem,
    private val intake: IntakeSubsystem,
    private val drive: DriveSubsystem,
    private val profiler: LoopProfiler,
    nanoTime: () -> Long = System::nanoTime,
    /** True while Auto Dog is driving onto a ball; the intake then runs unless the driver says otherwise. */
    private val autoDogIntake: () -> Boolean = { false }
) : Command() {
    private val blockerFeedDelay = BlockerFeedDelay(nanoTime)
    private val driveIntakeControls = DriveIntakeControls()
    private var g1 = ControlSnapshot()
    private var g2 = ControlSnapshot()

    val shooterControls = ShooterControls()
    var shooterPower = 0.0
        private set
    var intakePower = 0.0
        private set
    val intakeAssistEnabled: Boolean get() = driveIntakeControls.enabled
    val needsVelocityFeedback: Boolean get() = shooterPower > 0.0 && shooterControls.mode == ControlMode.VELOCITY_LQR

    init {
        named("Shooter and intake control")
        requires(shooter, intake)
    }

    /** Resolve the shooting mode before bulk I/O so LQR gets fresh feedback on its first frame. */
    fun sampleControls(g1: ControlSnapshot, g2: ControlSnapshot) {
        this.g1 = g1
        this.g2 = g2
        shooterControls.update(g1.y, g1.dpad_up || g2.dpad_up, g1.dpad_down || g2.dpad_down)
        shooterPower = shooterControls.requestedPower(g1.left_bumper, g1.right_bumper)
    }

    override val isDone: Boolean get() = false

    override fun update() = profiler.measure(LoopStage.MECHANISMS_TOTAL) {
        driveIntakeControls.update(g1.left_stick_button)
        val shooterMode = shooterControls.mode
        profiler.measure(LoopStage.SHOOTER_CONTROL) {
            shooter.setControlMode(shooterMode)
            if (shooterPower > 0.0) {
                shooter.updateShot(shooterPower, shooterMode)
            } else {
                shooter.setFlywheelPower(shooterPower)
            }
        }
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
        // G1 A still stops the intake, and any manual or feeding request wins over the chase.
        val chaseIntake = requestedIntakePower == 0.0 && !g1.a && autoDogIntake()
        val intakeRequest = if (chaseIntake) AutoDogTuning.intakePower else requestedIntakePower
        intakePower = blockerFeedDelay.apply(intakeRequest, shooter.blockerOpen)
        intake.setPower(intakePower)
    }

    override fun stop(interrupted: Boolean) {
        shooter.setManualBlockerOpen(false)
        shooter.setFlywheelPower(0.0)
        intake.setPower(0.0)
    }
}
