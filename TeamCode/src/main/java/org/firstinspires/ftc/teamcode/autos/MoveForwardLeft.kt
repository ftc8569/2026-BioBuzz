package org.firstinspires.ftc.teamcode.autos

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import java.util.function.LongSupplier

/** A single diagonal forward-left move at half wheel power for a quarter second. */
@Autonomous(name = "MoveForwardLeft")
class MoveForwardLeft @JvmOverloads constructor(
    private val nanoTime: LongSupplier = LongSupplier(System::nanoTime)
) : GuardedAuto() {
    private lateinit var motors: List<DcMotor>

    override fun initializeAuto() {
        motors = initializeDriveMotors("driveFL", "driveFR", "driveBL", "driveBR")
        for ((i, motor) in motors.withIndex()) {
            motor.power = 0.0
            motor.direction = if (i == 0 || i == 2) DcMotorSimple.Direction.REVERSE
                else DcMotorSimple.Direction.FORWARD
            motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        }
    }

    override fun startAuto() {
        startRoutine(object : Command() {
            private var startedNanos = 0L
            override val isDone: Boolean get() = nanoTime.asLong - startedNanos >= 250_000_000L

            init {
                requires(*motors.toTypedArray())
            }

            override fun start() {
                motors[0].power = 0.0
                motors[1].power = 0.5
                motors[2].power = 0.5
                motors[3].power = 0.0
                startedNanos = nanoTime.asLong
            }

            override fun stop(interrupted: Boolean) {
                var failure: Throwable? = null
                for (motor in motors) failure = attemptCleanup(failure) { motor.power = 0.0 }
                failure?.let { throw it }
            }
        })
    }

    override fun updateAuto() {
        if (updateRoutine()) stop()
    }
}
