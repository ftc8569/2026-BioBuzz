package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import dev.nextftc.core.subsystems.Subsystem
import org.firstinspires.ftc.teamcode.hardware.MotorOutputs
import kotlin.math.abs

class DriveSubsystem(hardwareMap: HardwareMap) : Subsystem {
    internal val motors = listOf("driveFL", "driveFR", "driveBL", "driveBR").map {
        hardwareMap.get(DcMotor::class.java, it)
    }
    private val outputs = MotorOutputs(motors)
    private var phasedIo = false
    internal var clockwiseTurnPower = 0.0
        private set
    var commandedPowerMagnitude = 0.0
        private set

    init {
        motors[0].direction = DcMotorSimple.Direction.REVERSE
        motors[2].direction = DcMotorSimple.Direction.REVERSE
    }

    internal fun enablePhasedIo() {
        phasedIo = true
        motors.forEachIndexed { i, motor ->
            motor.direction = if (i % 2 == 0) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }
        forceStop()
    }

    /** Manual and follower requests share the same acknowledged wheel commands. */
    private inline fun request(threshold: Double, power: (Int) -> Double) {
        var peak = 0.0
        for (i in motors.indices) {
            val effective = outputs.request(i, power(i), if (phasedIo) threshold else 0.0)
            peak = maxOf(peak, abs(effective))
        }
        commandedPowerMagnitude = peak
        if (!phasedIo) commitOutputs(force = true)
    }

    internal fun requestWheelPowers(powers: DoubleArray, powerThreshold: Double = 0.0) {
        clockwiseTurnPower = 0.0
        require(powers.size == motors.size)
        request(powerThreshold) { powers[it] }
    }

    internal fun commitOutputs(force: Boolean = false) {
        outputs.commit(force)
        // Forced writes bypass the normal deadband and can change the retained power.
        if (force) commandedPowerMagnitude = outputs.issuedMagnitude()
    }

    internal fun forceStop() {
        clockwiseTurnPower = 0.0
        outputs.requestAll(0.0)
        outputs.commit(force = true)
        commandedPowerMagnitude = 0.0
    }

    fun drive(forward: Double, strafe: Double, turn: Double) {
        val denominator = maxOf(abs(forward) + abs(strafe) + abs(turn), 1.0)
        val scale = 0.9 / denominator
        clockwiseTurnPower = turn * scale
        val frontLeftBackRight = forward + strafe
        val frontRightBackLeft = forward - strafe
        request(0.0) { i ->
            val wheel = when (i) {
                0 -> frontLeftBackRight + turn
                1 -> frontRightBackLeft - turn
                2 -> frontRightBackLeft + turn
                else -> frontLeftBackRight - turn
            }
            wheel * scale
        }
    }

    fun stop() = drive(0.0, 0.0, 0.0)
}
