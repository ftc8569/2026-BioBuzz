package org.firstinspires.ftc.teamcode.bench

import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.hardware.PollenBeam
import org.firstinspires.ftc.teamcode.hardware.PositionalServo
import org.firstinspires.ftc.teamcode.subsystems.FlywheelLqr
import org.firstinspires.ftc.teamcode.subsystems.FlywheelLqrConfig
import org.firstinspires.ftc.teamcode.subsystems.FlywheelVoltageTrim
import org.firstinspires.ftc.teamcode.teleop.controls.TurretCalibration
import org.firstinspires.ftc.teamcode.teleop.controls.TurretControl

// The positioner records successful writes. Keep SDK transport outside the timed work.
private object ServoSink : Servo {
    override fun setPosition(position: Double) = Unit
    override fun getPosition() = error("Unexpected servo read")
    override fun getController() = error("Unexpected controller read")
    override fun getPortNumber() = 0
    override fun getDirection() = Servo.Direction.FORWARD
    override fun setDirection(direction: Servo.Direction) = Unit
    override fun scaleRange(min: Double, max: Double) = Unit
    override fun getManufacturer() = error("Unexpected manufacturer read")
    override fun getDeviceName() = "Bench servo"
    override fun getConnectionInfo() = "Local"
    override fun getVersion() = 1
    override fun resetDeviceConfigurationForOpMode() = Unit
    override fun close() = Unit
}

/** Replay the same sampled mechanism inputs on the JVM and in Blood, resetting each batch. */
internal fun mechBench(count: Int): Double {
    val lqr = FlywheelLqr()
    val model = FlywheelLqrConfig(0.0024, 0.00015, 10.0, 3.0)
    val trim = FlywheelVoltageTrim()
    val calibration = TurretCalibration(1440.0, 1, -90.0, 90.0)
    var nowMs = 0L
    val turret = TurretControl { nowMs }
    turret.center(1000)
    val beams = Array(4) { PollenBeam(if (it == 3) 120 else 40) }
    val flower = PositionalServo(ServoSink, { 150L }) { nowMs * 1_000_000L }
    flower.confirmPosition(0.80)
    var total = 0.0
    repeat(count) { frame ->
        val elapsed = 17 + frame % 7
        nowMs += elapsed
        val dt = elapsed / 1000.0
        val target = if (frame % 128 < 64) 3240.0 else 3600.0
        if (frame % 64 == 0) trim.reset()
        val rpm = target - maxOf(0, 620 - frame % 32 * 48) + frame % 19 - 9
        val available = 11.5 + frame % 17 * 0.05
        val base = checkNotNull(lqr.calculate(rpm, target, dt, model))
        val volts = trim.apply(base, target - rpm, dt, available, 0.008).coerceIn(0.0, available)

        val sweep = frame % 80
        val ticks = 1000 + (if (sweep < 40) sweep - 20 else 60 - sweep) * 4
        val turn = turret.track(ticks, if (sweep < 40) 20.0 else -20.0, calibration)
        flower.update(if (frame % 48 < 24) 0.5125 else 0.80)
        var slots = 0
        for (i in beams.indices) {
            beams[i].update(frame % 40 >= 6 * (i + 1), nowMs)
            if (beams[i].occupied == true) slots++
        }
        total += volts + lqr.feedbackGain + trim.volts + turn + checkNotNull(flower.lastIssued) +
            slots + (if (turret.ready) 2.0 else 0.0) + (if (turret.faulted) 4.0 else 0.0)
    }
    return total
}
