package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.hardware.BLOCKER_REFERENCE_PROMPT
import org.firstinspires.ftc.teamcode.hardware.PositionalServo
import org.firstinspires.ftc.teamcode.hardware.positionalServo
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem

internal const val DIAGNOSTIC_BLOCKER_CLOSED = ShooterSubsystem.BLOCKER_CLOSED

/** Both diagnostics require a physical reference during INIT and a successful write at Start. */
internal class DiagnosticBlocker(private val servo: PositionalServo) {
    private var target = DIAGNOSTIC_BLOCKER_CLOSED
    var started = false
        private set
    val lastIssued: Double? get() = servo.lastIssued
    val closed: Boolean get() = lastIssued == DIAGNOSTIC_BLOCKER_CLOSED

    fun reference(pressed: Boolean, telemetry: Telemetry) {
        if (started) return
        servo.confirmOnPress(pressed, DIAGNOSTIC_BLOCKER_CLOSED)
        telemetry.addData("Blocker reference", if (servo.referenced) "Closed confirmed" else BLOCKER_REFERENCE_PROMPT)
        telemetry.update()
    }

    fun start() {
        target = DIAGNOSTIC_BLOCKER_CLOSED
        servo.update(target)
        started = true
    }

    fun update(close: Boolean, open: Boolean) {
        if (!started) return
        when {
            close -> target = DIAGNOSTIC_BLOCKER_CLOSED
            open -> target = ShooterSubsystem.BLOCKER_OPEN
        }
        servo.update(target)
    }

    fun stop() {
        started = false
        servo.cancel()
    }
}

/** Tests the blocker servo without running the shooter or intake. Remove game pieces first. */
@TeleOp(name = "Blocker Diagnostic", group = "Test")
class BlockerDiagnosticTeleOp : OpMode() {
    private lateinit var blocker: DiagnosticBlocker

    override fun init() {
        blocker = DiagnosticBlocker(hardwareMap.positionalServo("blocker"))
    }

    override fun init_loop() = blocker.reference(gamepad2.y, telemetry)
    override fun start() = blocker.start()

    override fun loop() {
        if (!blocker.started) return
        blocker.update(close = gamepad1.a, open = gamepad1.b)
        telemetry.addData("A: close / B: open", blocker.lastIssued ?: BLOCKER_REFERENCE_PROMPT)
        telemetry.update()
    }

    override fun stop() {
        if (::blocker.isInitialized) blocker.stop()
    }
}
