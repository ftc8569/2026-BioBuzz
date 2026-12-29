package org.firstinspires.ftc.teamcode.pedro

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import kotlin.math.*

/** Pedro Mecanum math, with hardware writes delegated to the shared output owner. */
internal class BufferedMecanum(private val submit: (DoubleArray, Double) -> Unit) : Drivetrain {
    // submit copies into the drive subsystem synchronously. Scaling queries never alias its output.
    private val lastPowers = DoubleArray(4)
    private val currentMix = DoubleArray(4)
    private val deltaMix = DoubleArray(4)

    private fun wheels(p: DrivePowers, out: DoubleArray): DoubleArray {
        val minus = p.forward() - p.strafe()
        val plus = p.forward() + p.strafe()
        out[0] = minus - p.turn()
        out[1] = plus + p.turn()
        out[2] = plus - p.turn()
        out[3] = minus + p.turn()
        return out
    }

    override fun drive(powers: DrivePowers, manual: Boolean) {
        val raw = wheels(powers, lastPowers)
        val scale = maxOf(1.0, raw.maxOf { abs(it) })
        for (i in raw.indices) raw[i] /= scale
        submit(raw, Constants.drivetrainConfig.powerThreshold.get())
    }
    override fun maxScaling(current: DrivePowers, delta: DrivePowers): Double {
        val a = wheels(current, currentMix)
        val b = wheels(delta, deltaMix)
        var scale = 1.0
        for (i in a.indices) {
            if (abs(b[i]) < 1e-9) continue
            val upper = (1.0 - a[i]) / b[i]
            val lower = (-1.0 - a[i]) / b[i]
            if (upper >= 0.0 && upper < scale) scale = upper
            if (lower >= 0.0 && lower < scale) scale = lower
        }
        return scale.coerceIn(0.0, 1.0)
    }
    override fun stop() = stop(false)
    override fun stop(brake: Boolean) {
        lastPowers.fill(0.0)
        submit(lastPowers, 0.0)
    }
    override fun debug(): Map<String, Any> = mapOf("wheelPowers" to lastPowers.toList())
    override fun interpolateVelocity(xRadius: Double, yRadius: Double, theta: Double): Double =
        1.0 / (abs(cos(theta))/xRadius + abs(sin(theta))/yRadius)
}
