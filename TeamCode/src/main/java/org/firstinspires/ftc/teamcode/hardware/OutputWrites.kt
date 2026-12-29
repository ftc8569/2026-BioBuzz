package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.DcMotorSimple
import kotlin.math.abs

/** Normal frames stop on the first failure. Shutdown still visits every channel. */
internal inline fun outputWrites(force: Boolean, count: Int, write: (Int) -> Unit) {
    if (!force) return repeat(count, write)
    var failure: Throwable? = null
    repeat(count) { i -> failure = attemptCleanup(failure) { write(i) } }
    failure?.let { throw it }
}

private fun Double.motorPower(): Double = if (isFinite()) coerceIn(-1.0, 1.0) else 0.0

/**
 * Cache one acknowledged command per motor or CR servo. The same decision determines
 * both what intake assist sees during compute and what the SDK receives at commit.
 */
internal class MotorOutputs(private val motors: List<DcMotorSimple>) {
    private val desired = DoubleArray(motors.size)
    private val pending = BooleanArray(motors.size) { true }
    private val issued = DoubleArray(motors.size) { Double.NaN }

    fun request(i: Int, power: Double, threshold: Double = 0.0): Double {
        val value = power.motorPower()
        val old = issued[i]
        // A zero crossing always takes effect, even inside Pedro's deadband.
        val crossesZero = (old < 0.0) != (value < 0.0) || (old > 0.0) != (value > 0.0)
        pending[i] = old.isNaN() || (old != value && (crossesZero || abs(value - old) >= threshold))
        desired[i] = value
        return if (pending[i]) value else old
    }

    fun requestAll(power: Double) {
        val value = power.motorPower()
        for (i in desired.indices) {
            desired[i] = value
            pending[i] = value != issued[i]
        }
    }

    fun commit(force: Boolean = false) {
        outputWrites(force, motors.size) { i ->
            val value = desired[i]
            if (force || pending[i]) {
                motors[i].power = value
                issued[i] = value
                pending[i] = false
            }
        }
    }

    /** Autonomous sends every request immediately, including repeated commands. */
    fun writeNow(power: Double) {
        val value = power.motorPower()
        for (i in motors.indices) motors[i].power = value
    }

    fun issuedMagnitude(): Double {
        var peak = 0.0
        for (value in issued) if (value.isFinite()) peak = maxOf(peak, abs(value))
        return peak
    }

    fun forget() {
        issued.fill(Double.NaN)
        pending.fill(true)
    }
}
