package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.hardware.outputWrites
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import dev.nextftc.core.subsystems.Subsystem
import kotlin.math.abs

class DriveSubsystem(hardwareMap: HardwareMap) : Subsystem {
    private val frontLeft = hardwareMap.get(DcMotor::class.java, "driveFL")
    private val frontRight = hardwareMap.get(DcMotor::class.java, "driveFR")
    private val backLeft = hardwareMap.get(DcMotor::class.java, "driveBL")
    private val backRight = hardwareMap.get(DcMotor::class.java, "driveBR")

    internal val motors = listOf(frontLeft, frontRight, backLeft, backRight)
    private var phasedIo = false
    private val desired = DoubleArray(4)
    private val manualPowers = DoubleArray(4)
    private val committed = DoubleArray(4) { Double.NaN }
    private var threshold = 0.0

    internal fun enablePhasedIo() {
        phasedIo = true
        // Establish modes once; no recurring mode/direction traffic in the loop.
        motors.forEachIndexed { index, motor ->
            motor.direction = if (index == 0 || index == 2) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        }
        forceStop()
    }

    /** Both manual and Pedro requests go through this one output cache. */
    internal fun requestWheelPowers(powers: DoubleArray, powerThreshold: Double = 0.0) {
        require(powers.size == 4)
        for (i in desired.indices) desired[i] = if (powers[i].isFinite()) powers[i].coerceIn(-1.0, 1.0) else 0.0
        threshold = powerThreshold
        // Intake assist computes in this frame, so expose what the writer will actually
        // send/retain, including Pedro's deadband against the last successful command.
        commandedPowerMagnitude = desired.indices.maxOf { i ->
            abs(if (shouldWrite(i)) desired[i] else committed[i])
        }
        if (!phasedIo) commitOutputs(force = true)
    }

    private fun shouldWrite(i: Int): Boolean {
        val previous = committed[i]
        val value = desired[i]
        return previous.isNaN() || (value != previous &&
            (abs(value - previous) >= threshold || kotlin.math.sign(value) != kotlin.math.sign(previous)))
    }

    internal fun commitOutputs(force: Boolean = false) {
        outputWrites(force, motors.size) { i ->
            val motor = motors[i]
            val value = desired[i]
            if (force || shouldWrite(i)) {
                motor.power = value
                committed[i] = value
            }
        }
        commandedPowerMagnitude = committed.maxOf { if (it.isFinite()) abs(it) else 0.0 }
    }

    internal fun forceStop() {
        desired.fill(0.0)
        commitOutputs(force = true)
    }

    var commandedPowerMagnitude = 0.0
        private set

    init {
        frontLeft.direction = DcMotorSimple.Direction.REVERSE
        backLeft.direction = DcMotorSimple.Direction.REVERSE
    }

    fun drive(forward: Double, strafe: Double, turn: Double) {
        val denominator = maxOf(abs(forward) + abs(strafe) + abs(turn), 1.0)
        manualPowers[0] = (forward + strafe + turn) / denominator * 0.9
        manualPowers[1] = (forward - strafe - turn) / denominator * 0.9
        manualPowers[2] = (forward - strafe + turn) / denominator * 0.9
        manualPowers[3] = (forward + strafe - turn) / denominator * 0.9
        requestWheelPowers(manualPowers)
    }

    fun stop() = drive(0.0, 0.0, 0.0)
}
