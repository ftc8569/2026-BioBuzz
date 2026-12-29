package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.hardware.lynx.commands.core.LynxGetBulkInputDataResponse
import dev.anygeneric.blazeftc.Hub
import dev.anygeneric.blazeftc.InterfaceAccessor.ModuleStatus
import dev.anygeneric.blazeftc.engageBioBuzzBulk
import dev.anygeneric.blazeftc.module_status

/** One producer per hub. JNI reuses its byte array, so copy only the Lynx payload. */
internal class BlazeBulkReads(private val module: LynxModule, private val clockMillis: () -> Double) {
    class ReadFailure(address: Int) : IllegalStateException("Bulk read failed on hub $address")

    private class Packet(val millis: Double, val bytes: ByteArray)
    @Volatile private var latest: Packet? = null
    private var installed: Packet? = null
    var updates = 0L
        private set
    var fallbacks = 0L
        private set

    fun receive(bytes: ByteArray) {
        latest = if (bytes.size >= PAYLOAD_SIZE) Packet(clockMillis(), bytes.copyOf(PAYLOAD_SIZE)) else null
    }

    /** Only the OpMode thread touches the SDK cache. It stays in MANUAL until stop. */
    fun beginFrame() {
        val packet = latest
        if (packet == null || clockMillis() - packet.millis !in 0.0..20.0) {
            installed = null
            fallbacks++
            // Startup or stalled stream. Never continue with a stale beam or flywheel reading.
            if (module.bulkData.isFake) throw ReadFailure(module.moduleAddress)
        } else if (packet !== installed) {
            val response = LynxGetBulkInputDataResponse(module)
            response.fromPayloadByteArray(packet.bytes)
            cache.set(module, constructor.newInstance(response, false))
            installed = packet
            updates++
        }
    }

    fun summary() = "hub${module.moduleAddress} updates=$updates fallbacks=$fallbacks"

    companion object {
        private const val PAYLOAD_SIZE = 34
        // Same SDK 12 cache boundary as BlazeFTC 0.1.68t. Resolve before starting native reads.
        private val cache = LynxModule::class.java.getDeclaredField("lastBulkData").apply { isAccessible = true }
        private val constructor = LynxModule.BulkData::class.java.getDeclaredConstructor(
            LynxGetBulkInputDataResponse::class.java, Boolean::class.javaPrimitiveType
        ).apply { isAccessible = true }

        fun attach(modules: List<LynxModule>, clockMillis: () -> Double): List<BlazeBulkReads> {
            val seen = mutableSetOf<Hub>()
            return modules.mapNotNull { module ->
                val hub = when (module.module_status()) {
                    ModuleStatus.Internal -> Hub.CtrlHub
                    ModuleStatus.RS485, ModuleStatus.USB -> Hub.ExHub
                    ModuleStatus.ServoHub -> return@mapNotNull null
                }
                check(seen.add(hub)) { "Blaze supports only one $hub" }
                BlazeBulkReads(module, clockMillis).also { engageBioBuzzBulk(hub, it::receive) }
            }
        }
    }
}
