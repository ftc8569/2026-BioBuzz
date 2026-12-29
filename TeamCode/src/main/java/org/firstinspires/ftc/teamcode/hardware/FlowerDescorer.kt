package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo

internal class FlowerDescorer private constructor(
    private val left: PositionalServo,
    private val right: PositionalServo
) {
    private var deployed = false
    private var previousButton = false
    val status: String
        get() = if (deployed) "Deploy requested" else "Retract requested"

    fun start(button: Boolean) {
        // The operator starts TeleOp with both flowers physically retracted.
        left.confirmPosition(LEFT_RETRACTED)
        right.confirmPosition(RIGHT_RETRACTED)
        deployed = false
        previousButton = button
        update(button)
    }

    fun update(button: Boolean) {
        if (button && !previousButton) deployed = !deployed
        previousButton = button
        left.update(if (deployed) LEFT_DEPLOYED else LEFT_RETRACTED)
        right.update(if (deployed) RIGHT_DEPLOYED else RIGHT_RETRACTED)
    }

    fun cancel() {
        left.cancel()
        right.cancel()
    }

    companion object {
        const val LEFT_NAME = "flowerLeft"
        const val RIGHT_NAME = "flowerRight"
        private const val LEFT_DEPLOYED = 0.5125
        private const val RIGHT_DEPLOYED = 0.4875
        private const val LEFT_RETRACTED = 0.80
        private const val RIGHT_RETRACTED = 0.20

        fun find(map: HardwareMap, nanoTime: () -> Long): FlowerDescorer? {
            val left = map.tryGet(Servo::class.java, LEFT_NAME) ?: return null
            val right = map.tryGet(Servo::class.java, RIGHT_NAME) ?: return null
            val delay = { PositionalServoTuning.flowerStepMillis }
            return FlowerDescorer(
                left.withWaypointControl(LEFT_NAME, delay, nanoTime),
                right.withWaypointControl(RIGHT_NAME, delay, nanoTime)
            )
        }
    }
}
