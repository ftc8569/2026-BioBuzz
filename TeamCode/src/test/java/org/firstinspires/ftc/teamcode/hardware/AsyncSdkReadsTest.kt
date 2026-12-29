package org.firstinspires.ftc.teamcode.hardware

import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DigitalChannel
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

class AsyncSdkReadsTest {
    private var time = 0L
    private val hub = mock(LynxModule::class.java)
    private val packet = mock(LynxModule.BulkData::class.java)
    private val localizer = mock(Localizer::class.java)
    private val driver = mock(GoBildaPinpointDriver::class.java)
    private val reader = AsyncSdkReads(listOf(hub), localizer, driver, LoopProfiler { time }) { time / 1e6 }

    init {
        `when`(hub.bulkData).thenReturn(packet)
        `when`(localizer.state()).thenReturn(MotionState.zero())
        `when`(driver.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.READY)
    }

    @Test fun `pinpoint outage rejects old pose and backs off while bulk reads continue`() {
        reader.poll()
        val initial = reader.fresh()!!
        time = 15_000_000
        doThrow(IllegalStateException("I2C")).doNothing().`when`(localizer).update()
        reader.poll()
        assertNull(reader.fresh())
        time += 99_000_000
        reader.poll()
        assertEquals(time, reader.beginFrame().started)
        assertNull(reader.fresh())
        time += 1_000_000
        reader.poll()
        assertNotSame(initial, reader.fresh())
        assertEquals(115.0, reader.fresh()!!.millis, 0.0)
        verify(localizer, times(3)).update()
    }

    @Test fun `slow packet cannot refresh its own age and fake data cannot authorize a frame`() {
        reader.poll()
        time += 51_000_000
        assertNull(reader.fresh())
        assertThrows(AsyncSdkReads.ReadFailure::class.java) { reader.beginFrame() }
        `when`(packet.isFake).thenReturn(true)
        assertThrows(AsyncSdkReads.ReadFailure::class.java) { reader.poll() }
    }

    @Test fun `bulk beam uses configured channel without querying direction`() {
        val beam = mock(DigitalChannel::class.java)
        `when`(hub.connectionInfo).thenReturn("USB (embedded); module 3")
        `when`(beam.connectionInfo).thenReturn("USB (embedded); module 3; digital port 1")
        val port = BulkPorts(listOf(hub)).beam(beam)
        reader.poll()
        assertTrue(reader.beginFrame().blocked(port))
        verify(packet).getDigitalChannelState(1)
        verify(beam, never()).state
    }

    @Test fun `controller can use a snapshot while I2C blocks and stop drains the worker`() {
        val entered = CountDownLatch(1)
        val release = CountDownLatch(1)
        doAnswer {
            entered.countDown()
            check(release.await(2, TimeUnit.SECONDS))
            null
        }.`when`(localizer).update()
        reader.start()
        try {
            assertTrue(entered.await(2, TimeUnit.SECONDS))
            val snapshot = reader.beginFrame()
            repeat(1000) { assertSame(snapshot, reader.beginFrame()) }
            assertNull(reader.fresh())
        } finally {
            reader.requestStop()
            release.countDown()
            reader.close()
        }
        assertNull(reader.fresh())
        verify(hub, times(2)).bulkData
    }
}
