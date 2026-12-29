package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import java.nio.ByteBuffer
import java.nio.ByteOrder
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*

class BlazeBulkReadsTest {
    private val hub = mock(LynxModule::class.java)
    private var now = 0.0
    private val stream = BlazeBulkReads(hub) { now }
    private val cache = LynxModule::class.java.getDeclaredField("lastBulkData").apply { isAccessible = true }
    private fun snapshot() = cache.get(hub) as LynxModule.BulkData

    @Test fun `SDK getters see one copied payload until the next frame`() {
        val packet = ByteBuffer.allocate(256).order(ByteOrder.LITTLE_ENDIAN)
            .put(0, 2).putInt(5, -321).putShort(18, 1234)
        stream.receive(packet.array())
        packet.array().fill(0)
        stream.beginFrame()
        val sample = snapshot()
        assertTrue(sample.getDigitalChannelState(1))
        assertFalse(sample.getDigitalChannelState(0))
        assertEquals(-321, sample.getMotorCurrentPosition(1))
        assertEquals(1234, sample.getMotorVelocity(0))
        stream.receive(packet.array())
        assertSame(sample, snapshot())
        stream.beginFrame()
        assertFalse(snapshot().getDigitalChannelState(1))
        assertEquals(0, snapshot().getMotorVelocity(0))
        verify(hub, never()).bulkData
    }

    @Test fun `missing malformed and expired packets refresh synchronously until recovery`() {
        val fallback = mock(LynxModule.BulkData::class.java)
        `when`(hub.bulkData).thenReturn(fallback)
        stream.beginFrame()
        stream.receive(ByteArray(34))
        stream.beginFrame()
        now = 20.1
        stream.beginFrame()
        stream.receive(ByteArray(33))
        stream.beginFrame()
        stream.receive(ByteArray(34))
        stream.beginFrame()
        assertEquals(3L, stream.fallbacks)
        verify(hub, times(3)).bulkData
        `when`(fallback.isFake).thenReturn(true)
        now += 21.0
        assertThrows(IllegalStateException::class.java) { stream.beginFrame() }
    }
}
