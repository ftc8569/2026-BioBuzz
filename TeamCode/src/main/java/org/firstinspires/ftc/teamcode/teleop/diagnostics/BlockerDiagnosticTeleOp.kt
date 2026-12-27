package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo

internal class BlockerPositions(val closed: Double, val open: Double)

/**
 * The servo positions the diagnostics may command. null: none, the diagnostics never move the blocker.
 *
 * They used 0.24 closed and 0.45 open, while the match code (ShooterSubsystem) has used 0.78 and 0.65
 * since October. A wrong pair can push the servo against a hard stop. Confirm the pair on the robot with
 * docs/robot-checklist.md step 2, then set for example BlockerPositions(closed = 0.78, open = 0.65).
 */
internal val CONFIRMED_BLOCKER_POSITIONS: BlockerPositions? = null
internal const val BLOCKER_UNCONFIRMED =
    "NOT MOVED: positions not confirmed (docs/robot-checklist.md, step 2)"

/**
 * Tests the blocker servo without running the shooter or intake. Remove game pieces first.
 * Does nothing but say why until [CONFIRMED_BLOCKER_POSITIONS] is set.
 */
@TeleOp(name = "Blocker Diagnostic", group = "Test")
class BlockerDiagnosticTeleOp internal constructor(private val positions: BlockerPositions?) : OpMode() {
    constructor() : this(CONFIRMED_BLOCKER_POSITIONS)

    private lateinit var blocker: Servo
    private var started = false

    override fun init() {
        blocker = hardwareMap.get(Servo::class.java, "blocker")
        started = false
    }

    override fun start() {
        started = true
        positions?.let { blocker.position = it.closed }
    }

    override fun loop() {
        if (!started) return
        if (positions == null) {
            telemetry.addData("Blocker", BLOCKER_UNCONFIRMED)
            telemetry.update()
            return
        }
        when {
            gamepad1.a -> blocker.position = positions.closed
            gamepad1.b -> blocker.position = positions.open
        }
        telemetry.addData("A: close / B: open", "%.2f", blocker.position)
        telemetry.update()
    }

    override fun stop() {
        if (started) positions?.let { blocker.position = it.closed }
        started = false
    }
}
