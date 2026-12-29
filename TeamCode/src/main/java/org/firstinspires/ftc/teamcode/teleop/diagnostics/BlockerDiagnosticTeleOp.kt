package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.hardware.PositionalServo
import org.firstinspires.ftc.teamcode.hardware.BLOCKER_REFERENCE_PROMPT
import org.firstinspires.ftc.teamcode.hardware.positionalServo

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem

internal const val DIAGNOSTIC_BLOCKER_CLOSED = ShooterSubsystem.BLOCKER_CLOSED

/** Tests the blocker servo without running the shooter or intake. Remove game pieces first. */
@TeleOp(name = "Blocker Diagnostic", group = "Test")
class BlockerDiagnosticTeleOp : OpMode() {
    private lateinit var blocker: PositionalServo
    private var started = false
    private var target = DIAGNOSTIC_BLOCKER_CLOSED

    override fun init() {
        blocker = hardwareMap.positionalServo("blocker")
        started = false
        target = DIAGNOSTIC_BLOCKER_CLOSED
    }

    override fun init_loop() {
        if (gamepad2.y) blocker.confirmPosition(DIAGNOSTIC_BLOCKER_CLOSED)
        telemetry.addData("Blocker reference", if (blocker.referenced) "Closed confirmed" else BLOCKER_REFERENCE_PROMPT)
        telemetry.update()
    }

    override fun start() {
        started = true
        blocker.update(DIAGNOSTIC_BLOCKER_CLOSED)
    }

    override fun loop() {
        if (!started) return
        when {
            gamepad1.a -> target = DIAGNOSTIC_BLOCKER_CLOSED
            gamepad1.b -> target = ShooterSubsystem.BLOCKER_OPEN
        }
        blocker.update(target)
        telemetry.addData("A: close / B: open", blocker.lastIssued ?: BLOCKER_REFERENCE_PROMPT)
        telemetry.update()
    }

    override fun stop() {
        if (::blocker.isInitialized) blocker.cancel()
        started = false
    }

}
