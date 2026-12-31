package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo

internal class PollenSensors(hardwareMap: HardwareMap, private val fourthEnabled: Boolean = true) {
    private val inputs = Array(4) { index ->
        hardwareMap.tryGet(DigitalChannel::class.java, "pollen${index + 1}")
            ?.apply { mode = DigitalChannel.Mode.INPUT }
    }
    private val beams = Array(4) { PollenBeam(if (it == 3) 120 else 40) }

    val hasInputs = inputs.any { it != null }
    val installed: Boolean = (0..2).all { inputs[it] != null }
    val sampled: Boolean get() = (0..2).all { beams[it].occupied != null }
    val occupied: Int get() = beams.count { it.occupied == true }
    val full: Boolean
        get() = (0..2).all { beams[it].occupied == true } &&
            (beams[3].occupied != false || !fourthEnabled)

    fun occupied(index: Int): Boolean? = beams[index].occupied
    fun rawBlocked(index: Int): Boolean? = beams[index].raw

    private var ports: Array<BulkPorts.Port?>? = null

    fun bind(lookup: BulkPorts) {
        ports = Array(inputs.size) { i -> inputs[i]?.let(lookup::beam) }
    }

    fun sample(nowMs: Long, frame: HubFrame? = null) {
        for (i in inputs.indices) {
            if (i == 3 && !fourthEnabled) continue
            val blocked = if (frame == null) inputs[i]?.let { !it.state }
                else checkNotNull(ports)[i]?.let(frame::blocked)
            beams[i].update(blocked, nowMs)
        }
    }
}

internal class TurretHardware private constructor(
    private val left: Servo,
    private val right: Servo
) {
    private var enabled = false
    private var lastLeft = Double.NaN
    private var lastRight = Double.NaN

    // Null releases PWM. Both 0.0 and 1.0 are real positions, even on shutdown.
    fun write(position: Double?, leftSign: Int, rightSign: Int) {
        if (position == null || position !in 0.0..1.0 || !validSigns(leftSign, rightSign)) {
            if (enabled) stop()
            return
        }
        val a = if (leftSign == 1) position else 1.0 - position
        val b = if (rightSign == 1) position else 1.0 - position
        enabled = true
        if (a != lastLeft) {
            left.position = a
            lastLeft = a
        }
        if (b != lastRight) {
            right.position = b
            lastRight = b
        }
    }

    fun stop() {
        lastLeft = Double.NaN
        lastRight = Double.NaN
        outputWrites(true, 2) { i ->
            val servo = if (i == 0) left else right
            (servo as PwmControl).setPwmDisable()
        }
        enabled = false
    }

    companion object {
        fun validSigns(left: Int, right: Int) = (left == 1 || left == -1) && (right == 1 || right == -1)

        fun find(map: HardwareMap): TurretHardware? {
            val left = map.tryGet(Servo::class.java, "turretLeft") ?: return null
            val right = map.tryGet(Servo::class.java, "turretRight") ?: return null
            if (left !is PwmControl || right !is PwmControl) return null
            val range = PwmControl.PwmRange(500.0, 2500.0)
            left.pwmRange = range
            right.pwmRange = range
            return TurretHardware(left, right)
        }
    }
}
