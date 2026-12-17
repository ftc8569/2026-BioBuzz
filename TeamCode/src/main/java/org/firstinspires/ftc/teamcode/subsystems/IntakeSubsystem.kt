package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.hardware.outputWrites
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import dev.nextftc.core.subsystems.Subsystem

class IntakeSubsystem(hardwareMap: HardwareMap) : Subsystem {
    private val intake1 = hardwareMap.get(DcMotorEx::class.java, "intake1")
    private val intake2 = hardwareMap.get(DcMotorEx::class.java, "intake2")

    private val motors = listOf(intake1, intake2)
    private var phasedIo = false
    private var desiredPower = 0.0
    private val committed = DoubleArray(2) { Double.NaN }
    internal fun enablePhasedIo() { phasedIo = true; forceStop() }
    internal fun commitOutputs(force: Boolean = false) {
        outputWrites(force, motors.size) { i ->
            val motor = motors[i]
            if (force || desiredPower != committed[i]) {
                motor.power = desiredPower
                committed[i] = desiredPower
            }
        }
    }
    internal fun forceStop() { desiredPower = 0.0; commitOutputs(force = true) }

    init {
        motors.forEachIndexed { index, motor ->
            motor.direction = if (index == 0) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            // A previous OpMode may leave the controller in an encoder or position mode.
            motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            motor.power = 0.0
            motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }
    }

    fun setPower(power: Double) {
        val clipped = if (power.isFinite()) power.coerceIn(-1.0, 1.0) else 0.0
        desiredPower = clipped
        if (!phasedIo) motors.forEach { it.power = clipped }
    }
}
