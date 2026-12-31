package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo

internal class FlowerDescorer private constructor(
    private val left: PositionalServo,
    private val right: PositionalServo
) {
    private enum class Pose(val left: Double, val right: Double, val status: String) {
        RETRACTED(0.80, 0.20, "Retract requested"),
        DEPLOYED(0.508, 0.492, "Deploy requested")
    }

    private var requested = Pose.RETRACTED
    private var previousButton = false
    val status: String get() = requested.status

    fun start(button: Boolean) {
        // The operator starts TeleOp with both flowers physically retracted.
        previousButton = button
        startRetracted()
        update(button)
    }

    fun update(button: Boolean) {
        if (button && !previousButton) {
            requested = if (requested == Pose.DEPLOYED) Pose.RETRACTED else Pose.DEPLOYED
        }
        previousButton = button
        move()
    }

    /** For an auto, which has no button: the bar is physically retracted when it starts. */
    fun startRetracted() {
        requested = Pose.RETRACTED
        left.confirmPosition(requested.left)
        right.confirmPosition(requested.right)
    }

    fun request(deployed: Boolean) {
        requested = if (deployed) Pose.DEPLOYED else Pose.RETRACTED
    }

    /** One step toward the requested position. Call every loop. */
    fun move() {
        left.update(requested.left)
        right.update(requested.right)
    }

    fun cancel() {
        left.cancel()
        right.cancel()
    }

    companion object {
        const val LEFT_NAME = "flowerLeft"
        const val RIGHT_NAME = "flowerRight"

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
