package dev.anygeneric.blazeftc

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver

// BlazeFTC 0.1.68t's PositionData discards the status word. Keep its bus discovery,
// then route the packet to a package-private byte handler before starting Rust.
internal fun engageBioBuzzPinpoint(driver: GoBildaPinpointDriver, receive: (ByteArray) -> Unit) {
    checkNotNull(BlazeDummyPlug.engagePinpointAccelerationAtFrequency(driver, -1) {})
    receivePackets("internalPinpointCallbackName", "biobuzzPinpoint", receive)
}

// The stock bulk callback writes lastBulkData asynchronously, even between two
// getters in a frame. Use its one-packet protocol but let the loop own that cache.
internal fun engageBioBuzzBulk(hub: Hub, receive: (ByteArray) -> Unit) {
    val suffix = if (hub == Hub.CtrlHub) "chub" else "exhub"
    BlazeFTC.sendProperty("attachBulkRead$suffix", "1")
    receivePackets("bulkReadCallbackName$suffix", "biobuzz$suffix", receive)
}

private fun receivePackets(property: String, name: String, receive: (ByteArray) -> Unit) {
    val keepReading = byteArrayOf(1)
    BlazeFTC.setByteHandler(name) {
        receive(it)
        keepReading
    }
    BlazeFTC.sendProperty(property, name)
}
