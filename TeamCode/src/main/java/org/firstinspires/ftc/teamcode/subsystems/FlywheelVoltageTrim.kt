package org.firstinspires.ftc.teamcode.subsystems

/** Bounded integral correction for residual model error, with conditional integration at saturation. */
internal class FlywheelVoltageTrim {
    var volts = 0.0
        private set

    fun reset() { volts = 0.0 }

    fun apply(base: Double, rpmError: Double, dt: Double, available: Double, gain: Double): Double {
        if (!gain.isFinite() || gain <= 0.0) {
            reset()
            return base
        }
        val step = rpmError * gain * dt.coerceAtMost(0.05)
        val current = base + volts
        val allowed = when {
            step > 0.0 && current < available -> minOf(step, available - current)
            step < 0.0 && current > 0.0 -> maxOf(step, -current)
            else -> return current
        }
        volts = (volts + allowed).coerceIn(-1.0, 1.0)
        return base + volts
    }
}
