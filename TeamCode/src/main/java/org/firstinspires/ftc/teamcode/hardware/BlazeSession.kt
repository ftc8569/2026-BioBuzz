package org.firstinspires.ftc.teamcode.hardware

import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import dev.anygeneric.blazeftc.BlazeDummyPlug
import dev.anygeneric.blazeftc.engageBioBuzzPinpoint
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.pedro.PinpointHeadingLocalizer
import java.nio.ByteBuffer
import java.nio.ByteOrder

/** One session per OpMode. Only immutable, complete samples cross the JNI thread boundary. */
internal class BlazeSession(private val clockMillis: () -> Double) {
    data class Sample(val millis: Double, val state: MotionState)

    @Volatile private var latest: Sample? = null

    private var frames = 0L
    private var unavailable = 0L
    private var hubs = emptyList<BlazeBulkReads>()
    val bulkFallbacks: Long get() = hubs.sumOf { it.fallbacks }

    fun summary() = "frames=$frames pinpointUnavailable=$unavailable " + hubs.joinToString(" ") { it.summary() }

    fun beginFrame() {
        frames++
        for (i in hubs.indices) hubs[i].beginFrame()
    }

    fun initialize(hardware: HardwareMap) = BlazeDummyPlug.initializeBlazeFTC(hardware)

    fun start(hardware: HardwareMap) {
        engageBioBuzzPinpoint(hardware.get(GoBildaPinpointDriver::class.java, "pinpoint"), ::receive)
        hubs = BlazeBulkReads.attach(hardware.getAll(LynxModule::class.java), clockMillis)
        BlazeDummyPlug.run(0)
    }

    fun close() = BlazeDummyPlug.closeBlazeFTC()

    // Rust reuses a larger JNI buffer. Decode the 40-byte prefix before returning.
    internal fun receive(bytes: ByteArray) {
        val millis = clockMillis()
        latest = decode(bytes, millis)
    }

    fun fresh(): Sample? {
        val sample = latest?.takeIf { clockMillis() - it.millis in 0.0..20.0 }
        if (sample == null) unavailable++
        return sample
    }

    private fun decode(bytes: ByteArray, millis: Double): Sample? {
        if (bytes.size < 40) return null
        val data = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN)
        if (data.int != 1) return null // READY alone, with no calibration or fault bits.
        for (offset in 16..36 step 4) if (!data.getFloat(offset).isFinite()) return null
        val pose = Pose(
            data.getFloat(16) / 25.4, data.getFloat(20) / 25.4,
            PinpointHeadingLocalizer.toRobotHeading(data.getFloat(24).toDouble())
        )
        val velocity = Velocity(
            data.getFloat(28) / 25.4, data.getFloat(32) / 25.4,
            data.getFloat(36) * Constants.PINPOINT_HEADING_DIRECTION
        )
        return Sample(millis, MotionState.ofVelocity(pose, velocity))
    }
}
