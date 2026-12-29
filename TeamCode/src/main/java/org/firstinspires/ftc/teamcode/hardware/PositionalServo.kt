package org.firstinspires.ftc.teamcode.hardware

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import dev.frozenmilk.sinister.loading.Pinned
import kotlin.math.abs

@Configurable @Pinned
class PositionalServoTuning {
    @Pinned companion object {
        @JvmField @Volatile var blockerStepMillis = 150L
        @JvmField @Volatile var flowerStepMillis = 150L
    }
}

internal const val BLOCKER_REFERENCE_PROMPT = "Verify the blocker is physically closed, then press G2 Y in INIT"

internal fun HardwareMap.positionalServo(name: String, nanoTime: () -> Long = System::nanoTime): PositionalServo =
    get(Servo::class.java, name).withWaypointControl(name, { PositionalServoTuning.blockerStepMillis }, nanoTime)

internal fun Servo.withWaypointControl(
    name: String, delayMillis: () -> Long, nanoTime: () -> Long = System::nanoTime
): PositionalServo {
    check(this is PwmControl) { "Positional servo '$name' requires adjustable PWM" }
    pwmRange = PwmControl.PwmRange(500.0, 2500.0)
    return PositionalServo(this, delayMillis, nanoTime)
}

/** Recompute one waypoint from the latest target at each loop tick. */
internal class PositionalServo(
    private val servo: Servo,
    private val delayMillis: () -> Long,
    private val nanoTime: () -> Long = System::nanoTime
) {
    private var reference = Double.NaN
    private var issued = Double.NaN
    private var sawRelease = false
    private var moved = false
    private var lastMotionWrite = 0L
    val lastIssued: Double? get() = issued.takeUnless { it.isNaN() }
    val referenced: Boolean get() = !reference.isNaN()

    /** A button held through INIT cannot establish the physical starting position. */
    fun confirmOnPress(pressed: Boolean, position: Double) {
        if (!pressed) sawRelease = true
        else if (sawRelease) confirmPosition(position)
    }

    fun confirmPosition(position: Double) {
        require(position in 0.0..1.0)
        if (!referenced) reference = position
    }

    fun update(target: Double) {
        require(target in 0.0..1.0)
        if (!referenced || target == issued) return
        if (moved) {
            val delay = delayMillis().coerceIn(1, 60_000) * 1_000_000L
            if (nanoTime() - lastMotionWrite < delay) return
        }
        val from = if (issued.isNaN()) reference else issued
        val delta = target - from
        val next = if (abs(delta) <= 0.25) target else from + delta.coerceIn(-0.25, 0.25)
        // A failed write must leave the previous waypoint and delay unchanged.
        servo.position = next
        issued = next
        if (next != from) {
            lastMotionWrite = nanoTime()
            moved = true
        }
    }

    fun cancel() {
        sawRelease = false
        reference = Double.NaN
        issued = Double.NaN
        moved = false
    }
}
