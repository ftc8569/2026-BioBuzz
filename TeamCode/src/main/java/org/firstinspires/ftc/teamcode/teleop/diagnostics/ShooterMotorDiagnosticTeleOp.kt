package org.firstinspires.ftc.teamcode.teleop.diagnostics

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import org.firstinspires.ftc.teamcode.hardware.BLOCKER_REFERENCE_PROMPT
import org.firstinspires.ftc.teamcode.hardware.HubBulkCaching
import org.firstinspires.ftc.teamcode.hardware.PositionalServo
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.hardware.outputWrites
import org.firstinspires.ftc.teamcode.hardware.positionalServo
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem

/** Drives the flywheels directly and holds the blocker closed after Start. Clear the wheels first. */
@TeleOp(name = "Shooter Motor Diagnostic", group = "Test")
class ShooterMotorDiagnosticTeleOp : OpMode() {
    private lateinit var shooter1: DcMotorEx
    private lateinit var shooter2: DcMotorEx
    private lateinit var primaryEncoder: DcMotorEx
    private lateinit var blocker: PositionalServo
    private var started = false
    private val hubs = HubBulkCaching()
    private var initialPosition1 = 0
    private var initialPosition2 = 0

    override fun init() {
        val failure = attemptCleanup(null, ::initialize) ?: return
        attemptCleanup(failure, ::stop)
        throw failure
    }

    private fun initialize() {
        // A preceding NextFTC OpMode can leave MANUAL caching enabled. Bypass that cache
        // for this diagnostic so zero counts cannot be explained by a stale bulk read.
        hubs.disable(hardwareMap.getAll(LynxModule::class.java))
        shooter1 = hardwareMap.get(DcMotorEx::class.java, "shooter1")
        shooter2 = hardwareMap.get(DcMotorEx::class.java, "shooter2")
        primaryEncoder = hardwareMap.get(DcMotorEx::class.java, ShooterSubsystem.PRIMARY_ENCODER_PORT)
        blocker = hardwareMap.positionalServo("blocker")
        // Reverse both motor polarities while preserving logical forward/reverse controls.
        shooter1.direction = DcMotorSimple.Direction.FORWARD
        shooter2.direction = DcMotorSimple.Direction.REVERSE
        shooter1.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        shooter2.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        shooter1.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        shooter2.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        shooter1.power = 0.0
        shooter2.power = 0.0
        initialPosition1 = primaryEncoder.currentPosition
        initialPosition2 = shooter2.currentPosition
        started = false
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
        // Hold X or Y for one motor, B for both. Right trigger raises power to 0.80.
        val power = 0.25 + 0.55 * gamepad1.right_trigger.toDouble().coerceIn(0.0, 1.0)
        blocker.update(DIAGNOSTIC_BLOCKER_CLOSED)
        val closed = blocker.lastIssued == DIAGNOSTIC_BLOCKER_CLOSED
        shooter1.power = if (closed && (gamepad1.x || gamepad1.b)) power else 0.0
        shooter2.power = if (closed && (gamepad1.y || gamepad1.b)) power else 0.0

        if (!closed) telemetry.addData("Blocker", BLOCKER_REFERENCE_PROMPT)
        telemetry.addLine("Hold X: motor 1 | Y: motor 2 | B: both | RT: raise power")
        telemetry.addData("Power 1 / 2", "%.2f / %.2f", shooter1.power, shooter2.power)
        telemetry.addData("Raw encoder ticks/s 1 / 2", "%.0f / %.0f", primaryEncoder.velocity, shooter2.velocity)
        val position1 = primaryEncoder.currentPosition
        val position2 = shooter2.currentPosition
        telemetry.addData("Encoder position ticks 1 / 2", "%d / %d", position1, position2)
        telemetry.addData("Ticks moved since init 1 / 2", "%d / %d",
            position1.toLong() - initialPosition1, position2.toLong() - initialPosition2)
        telemetry.addData("Primary encoder (driveFL)", primaryEncoder.connectionInfo)
        telemetry.addData("Motor 1 connection", shooter1.connectionInfo)
        telemetry.addData("Motor 2 connection", shooter2.connectionInfo)
        telemetry.addData("Motor 1 profile", shooter1.motorType.name)
        telemetry.addData("Motor 2 profile", shooter2.motorType.name)
        telemetry.addLine("Bulk cache OFF: fresh reads. Spinning + zero counts: check encoder cables/ports.")
        telemetry.addData("Configured ticks/rev 1 / 2", "%.0f / %.0f",
            shooter1.motorType.ticksPerRev, shooter2.motorType.ticksPerRev)
        telemetry.addData("Configured max ticks/s 1 / 2", "%.0f / %.0f",
            shooter1.motorType.achieveableMaxTicksPerSecond,
            shooter2.motorType.achieveableMaxTicksPerSecond)
        telemetry.update()
    }

    override fun stop() {
        started = false
        if (::blocker.isInitialized) blocker.cancel()
        outputWrites(true, 3) {
            when (it) {
                0 -> if (::shooter1.isInitialized) shooter1.power = 0.0
                1 -> if (::shooter2.isInitialized) shooter2.power = 0.0
                2 -> hubs.restore()
            }
        }
    }
}
