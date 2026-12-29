package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.HardwareMap

internal class PollenSensors(hardwareMap: HardwareMap, private val fourthEnabled: Boolean = true) {
    private val inputs = Array(4) { index ->
        hardwareMap.tryGet(DigitalChannel::class.java, "pollen${index + 1}")
            ?.apply { mode = DigitalChannel.Mode.INPUT }
    }
    private val raw = arrayOfNulls<Boolean>(4)
    private val beams = Array(4) { PollenBeam(if (it == 3) 120 else 40) }

    val installed: Boolean get() = (0..2).all { inputs[it] != null }
    val sampled: Boolean get() = (0..2).all { beams[it].occupied != null }
    val occupied: Int get() = beams.count { it.occupied == true }
    val full: Boolean
        get() = (0..2).all { beams[it].occupied == true } &&
            (beams[3].occupied != false || !fourthEnabled)

    fun occupied(index: Int): Boolean? = beams[index].occupied
    fun rawBlocked(index: Int): Boolean? = raw[index]

    fun sample(nowMs: Long) {
        for (i in inputs.indices) {
            if (i == 3 && !fourthEnabled) continue
            raw[i] = inputs[i]?.let { !it.state }
            beams[i].update(raw[i], nowMs)
        }
    }
}

internal class TurretHardware private constructor(
    private val left: CRServo,
    private val right: CRServo,
    encoder: DcMotorEx
) {
    private val controller = encoder.controller
    private val port = encoder.portNumber
    private val previous = DoubleArray(2) { Double.NaN }
    var ticks = 0
        private set

    // Read raw channel ticks so reversing the paired intake motor cannot invert turret feedback.
    fun sample() { ticks = controller.getMotorCurrentPosition(port) }

    fun write(power: Double, leftSign: Int, rightSign: Int) {
        val command = if (power.isFinite() && (leftSign == 1 || leftSign == -1) &&
            (rightSign == 1 || rightSign == -1)) power.coerceIn(-0.25, 0.25) else 0.0
        val leftPower = command * leftSign
        val rightPower = command * rightSign
        if (leftPower != previous[0]) {
            left.power = leftPower
            previous[0] = leftPower
        }
        if (rightPower != previous[1]) {
            right.power = rightPower
            previous[1] = rightPower
        }
    }

    fun stop() {
        previous.fill(Double.NaN)
        outputWrites(true, 2) { if (it == 0) left.power = 0.0 else right.power = 0.0 }
    }

    companion object {
        fun find(map: HardwareMap): TurretHardware? {
            val left = map.tryGet(CRServo::class.java, "turretLeft") ?: return null
            val right = map.tryGet(CRServo::class.java, "turretRight") ?: return null
            val encoder = map.tryGet(DcMotorEx::class.java, "intake1") ?: return null
            return TurretHardware(left, right, encoder)
        }
    }
}
