package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import dev.nextftc.core.subsystems.Subsystem
import org.firstinspires.ftc.teamcode.hardware.MotorOutputs

class IntakeSubsystem(hardwareMap: HardwareMap) : Subsystem {
    private val motors = listOf("intake1", "intake2").map { hardwareMap.get(DcMotorEx::class.java, it) }
    private val outputs = MotorOutputs(motors)
    private var phasedIo = false

    init {
        motors.forEachIndexed { index, motor ->
            motor.direction = if (index == 0) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            // A previous OpMode can leave the controller in an encoder or position mode.
            motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            motor.power = 0.0
            motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }
    }

    internal fun enablePhasedIo() {
        phasedIo = true
        forceStop()
    }

    fun setPower(power: Double) {
        outputs.requestAll(power)
        if (!phasedIo) outputs.writeNow(power)
    }

    internal fun commitOutputs(force: Boolean = false) = outputs.commit(force)

    internal fun forceStop() {
        outputs.requestAll(0.0)
        outputs.commit(force = true)
    }
}
