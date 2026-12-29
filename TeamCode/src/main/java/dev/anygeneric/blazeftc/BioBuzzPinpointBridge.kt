package dev.anygeneric.blazeftc

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver

// BlazeFTC 0.1.68t's PositionData discards the status word. Keep its bus discovery,
// then route the packet to a package-private byte handler before starting Rust.
internal fun engageBioBuzzPinpoint(driver: GoBildaPinpointDriver, receive: (ByteArray) -> Unit) {
    checkNotNull(BlazeDummyPlug.engagePinpointAccelerationAtFrequency(driver, -1) {})
    val name = "biobuzzPinpoint"
    val keepReading = byteArrayOf(1)
    BlazeFTC.setByteHandler(name) {
        receive(it)
        keepReading
    }
    BlazeFTC.sendProperty("internalPinpointCallbackName", name)
}
