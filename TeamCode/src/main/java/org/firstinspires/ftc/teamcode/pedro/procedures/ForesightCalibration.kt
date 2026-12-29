package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.utils.Angle
import com.pedropathing.utils.Utils
import kotlin.math.*

internal enum class ForesightAxis {
    FORWARD, STRAFE, HEADING;

    fun powers(value: Double, correction: Double = 0.0) = when (this) {
        FORWARD -> DrivePowers(value, 0.0, correction)
        STRAFE -> DrivePowers(0.0, value, correction)
        HEADING -> DrivePowers(0.0, 0.0, value)
    }
}

internal class ForesightSpeed {
    private val samples = DoubleArray(10)
    private var next = 0

    fun record(velocity: Double) {
        samples[next] = abs(velocity)
        next = (next + 1) % samples.size
    }

    fun average() = samples.indices.sumOf { samples[(next + it) % samples.size] } / samples.size
}

internal class ForesightDeceleration(private var velocity: Double, private var nanos: Long) {
    private var sum = 0.0
    private var count = 0

    fun sample(now: Long, speed: Double): Boolean {
        val dt = (now - nanos) / 1e9
        if (dt > 0) {
            sum += (speed - velocity) / dt
            count++
        }
        velocity = speed
        nanos = now
        return abs(speed) <= 1.0
    }

    fun average() = if (count == 0) 0.0 else abs(sum / count)
}

internal data class ForesightResponse(val gain: Double, val tau: Double) {
    fun kp(alpha: Double) = tau * alpha * alpha / gain
    val coast get() = 1.0 / gain
    val brake get() = coast * .85

    companion object {
        const val POWER = .4
        const val RUNTIME = 1.2

        /** Estimate steady speed from the last 15 samples and fit the 10–80% rise. */
        fun fit(times: List<Double>, velocities: List<Double>): ForesightResponse {
            require(times.size == velocities.size && times.size >= 4) { "Failed calibration." }
            val start = maxOf(0, velocities.size - 15)
            var sum = 0.0
            for (i in start until velocities.size) sum += abs(velocities[i])
            val gain = sum / (velocities.size - start) / POWER
            require(gain.isFinite() && gain > 0.0) { "Failed calibration." }
            val x = ArrayList<Double>()
            val y = ArrayList<Double>()
            for (i in times.indices) {
                val speed = abs(velocities[i]) / POWER
                if (speed > .8 * gain || speed < .1 * gain) continue
                x.add(times[i])
                y.add(ln(gain - speed))
            }
            require(x.size >= 2) { "Failed calibration." }
            val slope = Utils.linearFit(x.toTypedArray(), y.toTypedArray())[1]
            require(slope.isFinite() && slope != 0.0) { "Failed calibration." }
            return ForesightResponse(gain, -1.0 / slope)
        }
    }
}

internal data class ForesightBrake(val linear: Double, val quadratic: Double) {
    fun turn(kp: Double, heading: Double, omega: Double): Double {
        val stopping = linear * omega + quadratic * omega * omega * sign(omega)
        val error = Angle.normalizeSigned(-heading) - stopping
        return (kp * error).coerceIn(-.3, 1.0) / 2
    }

    companion object {
        fun fit(samples: List<DoubleArray>): ForesightBrake {
            val coefficients = Utils.quadraticFit(samples)
            return ForesightBrake(coefficients[0], coefficients[1])
        }
    }
}

/** Alternate trial directions, measuring coast distance after a small opposing drive command. */
internal class ForesightTrials(
    private val axis: ForesightAxis,
    distance: Double = 36.0,
    private val heading: ForesightBrake = ForesightBrake(0.0, 0.0),
    private val kp: Double = 0.0
) {
    private enum class Phase { DRIVE, BRAKE, WAIT, DONE }

    private val spin = axis == ForesightAxis.HEADING
    private val count = if (spin) 12 else 5
    private val maxPower = if (axis == ForesightAxis.FORWARD) .7 else 1.0
    private val minPower = if (spin) .2 else .3
    private val distance = maxOf(distance, 15.0)
    private var phase = Phase.DRIVE
    private var since = 0.0
    private var previousHeading = 0.0
    private var totalHeading = 0.0
    private var speed = 0.0
    private var startX = 0.0
    private var startY = 0.0
    private var startHeading = 0.0
    private val samples = ArrayList<DoubleArray>(count)

    val done get() = phase == Phase.DONE
    fun initial() = axis.powers(maxPower)
    fun fit() = ForesightBrake.fit(samples)

    /** A null command asks the host to stop the drivetrain during idle and on completion. */
    fun update(now: Double, x: Double, y: Double, yaw: Double, velocity: Double, omega: Double): DrivePowers? {
        val elapsed = now - since
        if (done) return null
        if (phase == Phase.WAIT) {
            if (elapsed > 1.0) phase = Phase.DRIVE
            return null
        }
        totalHeading += Angle.normalizeSigned(yaw - previousHeading)
        previousHeading = yaw
        val positive = samples.size % 2 == 0
        val direction = if (positive) 1.0 else -1.0
        val currentSpeed = if (spin) abs(omega) else velocity
        if (phase == Phase.DRIVE) {
            val reached = when (axis) {
                ForesightAxis.HEADING -> elapsed > 2.0
                ForesightAxis.FORWARD -> if (positive) abs(x) >= distance else abs(x) <= 12.0
                ForesightAxis.STRAFE -> if (positive) abs(y) > distance else abs(y) <= 6.0
            }
            if (reached) {
                phase = Phase.BRAKE
                since = now
                startX = x
                startY = y
                startHeading = totalHeading
                speed = currentSpeed
            }
        } else {
            val moving = if (spin) currentSpeed > .001 && elapsed < 3.0 else currentSpeed > .25 && elapsed < 7.0
            if (!moving) {
                val coast = if (spin) abs(totalHeading - startHeading) else hypot(x - startX, y - startY)
                samples.add(doubleArrayOf(speed, coast))
                since = now
                phase = when {
                    samples.size == count -> Phase.DONE
                    spin -> Phase.DRIVE
                    else -> Phase.WAIT
                }
                return null
            }
        }
        val turn = if (spin) 0.0 else heading.turn(kp, yaw, omega)
        val power = if (phase == Phase.BRAKE) {
            -(abs(turn) + .001)
        } else {
            val fraction = samples.size.toDouble() / (count - 1)
            minPower + (1.0 - fraction.pow(1.5)) * (maxPower - minPower)
        }
        return axis.powers(direction * power, turn)
    }
}
