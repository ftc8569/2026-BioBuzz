package org.firstinspires.ftc.teamcode.teleop

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import org.firstinspires.ftc.teamcode.pedro.Constants
import kotlin.math.*

/** Pedro 3.0.1 Mecanum math, with hardware writes delegated to the shared output owner. */
internal class BufferedMecanum(private val submit: (DoubleArray, Double) -> Unit) : Drivetrain {
    private var lastPowers = DoubleArray(4)
    private fun wheels(p: DrivePowers) = doubleArrayOf(
        p.forward() - p.strafe() - p.turn(), p.forward() + p.strafe() + p.turn(),
        p.forward() + p.strafe() - p.turn(), p.forward() - p.strafe() + p.turn())

    override fun drive(powers: DrivePowers, manual: Boolean) {
        val raw = wheels(powers)
        val scale = maxOf(1.0, raw.maxOf { abs(it) })
        for (i in raw.indices) raw[i] /= scale
        lastPowers = raw
        submit(raw, Constants.drivetrainConfig.powerThreshold.get())
    }
    override fun maxScaling(current: DrivePowers, delta: DrivePowers): Double {
        val a = wheels(current)
        val b = wheels(delta)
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
        lastPowers = DoubleArray(4)
        submit(lastPowers, 0.0)
    }
    override fun debug(): Map<String, Any> = mapOf("wheelPowers" to lastPowers.toList())
    override fun interpolateVelocity(xRadius: Double, yRadius: Double, theta: Double): Double =
        1.0 / (abs(cos(theta))/xRadius + abs(sin(theta))/yRadius)
}
