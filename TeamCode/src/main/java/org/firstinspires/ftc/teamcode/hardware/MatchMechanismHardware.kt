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
    left: CRServo,
    right: CRServo,
    private val encoder: DcMotorEx
) {
    private val controller = encoder.controller
    private val port = encoder.portNumber
    private val outputs = MotorOutputs(listOf(left, right))
    var ticks = 0
        private set

    // Read raw channel ticks so reversing the paired intake motor cannot invert turret feedback.
    private var bulkPort: BulkPorts.Port? = null
    fun bind(lookup: BulkPorts) { bulkPort = lookup.motor(encoder) }
    fun sample(frame: HubFrame? = null) {
        ticks = if (frame == null) controller.getMotorCurrentPosition(port) else frame.ticks(checkNotNull(bulkPort))
    }

    fun write(power: Double, leftSign: Int, rightSign: Int) {
        val command = if (power.isFinite() && validSigns(leftSign, rightSign)) power.coerceIn(-0.25, 0.25) else 0.0
        outputs.request(0, command * leftSign)
        outputs.request(1, command * rightSign)
        outputs.commit()
    }

    fun stop() {
        outputs.requestAll(0.0)
        try {
            outputs.commit(force = true)
        } finally {
            outputs.forget()
        }
    }

    companion object {
        fun validSigns(left: Int, right: Int) = (left == 1 || left == -1) && (right == 1 || right == -1)

        fun find(map: HardwareMap): TurretHardware? {
            val left = map.tryGet(CRServo::class.java, "turretLeft") ?: return null
            val right = map.tryGet(CRServo::class.java, "turretRight") ?: return null
            val encoder = map.tryGet(DcMotorEx::class.java, "intake1") ?: return null
            return TurretHardware(left, right, encoder)
        }
    }
}
