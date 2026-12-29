package org.firstinspires.ftc.teamcode.hardware

import java.nio.ByteBuffer
import java.nio.ByteOrder
import org.junit.Assert.*
import org.junit.Test

class BlazePinpointTest {
    private var now = 100.0
    private val stream = BlazePinpoint { now }
    private val packet = ByteBuffer.allocate(256).order(ByteOrder.LITTLE_ENDIAN)
        .putInt(0, 1).putFloat(16, 254f).putFloat(20, -127f).putFloat(24, 0.5f)
        .putFloat(28, -254f).putFloat(32, 127f).putFloat(36, 1.5f)

    @Test fun `callback snapshots the reusable JNI buffer in robot units and axes`() {
        stream.receive(packet.array())
        packet.array().fill(0)
        now += 4
        val sample = stream.fresh()!!
        assertEquals(100.0, sample.millis, 0.0)
        val pose = sample.state.pose()
        val velocity = sample.state.velocity()
        assertEquals(10.0, pose.x(), 1e-6)
        assertEquals(-5.0, pose.y(), 1e-6)
        assertEquals(2 * Math.PI - 0.5, pose.heading(), 1e-6)
        assertEquals(-10.0, velocity.vx, 1e-6)
        assertEquals(5.0, velocity.vy, 1e-6)
        assertEquals(-1.5, velocity.omega, 1e-6)
    }

    @Test fun `a fault invalidates the prior sample immediately and a new good packet recovers`() {
        val fault = packet.array().clone().apply { this[0] = 3 }
        val nan = ByteBuffer.wrap(packet.array().clone()).order(ByteOrder.LITTLE_ENDIAN)
            .putFloat(32, Float.NaN).array()
        for (bad in listOf(ByteArray(39), fault, nan)) {
            stream.receive(packet.array())
            assertNotNull(stream.fresh())
            stream.receive(bad)
            assertNull(stream.fresh())
        }
    }

    @Test fun `reads never refresh an old timestamp`() {
        assertNull(stream.fresh())
        stream.receive(packet.array())
        now += 20
        assertNotNull(stream.fresh())
        now += 0.1
        assertNull(stream.fresh())
        stream.receive(packet.array())
        assertNotNull(stream.fresh())
    }
}
