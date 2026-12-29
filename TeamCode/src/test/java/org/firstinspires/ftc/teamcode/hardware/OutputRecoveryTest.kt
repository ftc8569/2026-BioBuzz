package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem
import org.junit.Assert.*
import org.junit.Test
import org.mockito.Mockito.*

class OutputRecoveryTest {
    @Test fun `failed motor writes retry without resending successful channels`() {
        val map = mock(HardwareMap::class.java)
        val motors = listOf("driveFL", "driveFR", "driveBL", "driveBR").map { name ->
            mock(DcMotor::class.java).also { `when`(map.get(DcMotor::class.java, name)).thenReturn(it) }
        }
        val drive = DriveSubsystem(map)
        drive.enablePhasedIo()
        clearInvocations(*motors.toTypedArray())
        doThrow(IllegalStateException("interrupted")).doNothing().`when`(motors[1]).power = 0.5
        drive.requestWheelPowers(DoubleArray(4) { 0.5 })
        assertThrows(IllegalStateException::class.java) { drive.commitOutputs() }
        verifyNoInteractions(motors[2], motors[3])
        drive.commitOutputs()
        motors.forEachIndexed { index, motor ->
            verify(motor, times(if (index == 1) 2 else 1)).power = 0.5
        }
        clearInvocations(*motors.toTypedArray())
        drive.requestWheelPowers(doubleArrayOf(0.51, -0.01, 0.0, Double.NaN), 1.0)
        assertEquals(0.5, drive.commandedPowerMagnitude, 0.0)
        drive.commitOutputs()
        verifyNoInteractions(motors[0])
        verify(motors[1]).power = -0.01
        verify(motors[2]).power = 0.0
        verify(motors[3]).power = 0.0
        drive.commitOutputs(force = true)
        assertEquals(0.51, drive.commandedPowerMagnitude, 0.0)
    }

    @Test fun `failed commits consume the frame and shutdown retains independent errors`() {
        var writes = 0
        val frame = HardwareFrame({}, { writes++; throw IllegalArgumentException("bad output") })
        frame.begin()
        assertThrows(IllegalArgumentException::class.java) { frame.commit() }
        assertThrows(IllegalStateException::class.java) { frame.commit() }
        assertEquals(1, writes)

        val first = IllegalStateException("disconnected")
        val second = LinkageError("driver failed")
        val thrown = assertThrows(IllegalStateException::class.java) {
            outputWrites(true, 3) { if (it == 1) throw second else throw first }
        }
        assertSame(first, thrown)
        assertEquals(listOf(second), thrown.suppressed.toList())
    }

    @Test fun `cache restore retries only hubs whose mode was not restored`() {
        val first = mock(LynxModule::class.java)
        val second = mock(LynxModule::class.java)
        val hubs = listOf(first, second)
        val cache = HubBulkCaching()
        for (hub in hubs) `when`(hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.AUTO,
            LynxModule.BulkCachingMode.MANUAL)
        cache.enableManual(hubs)
        cache.disable(hubs)
        doThrow(IllegalStateException("driver failed")).doNothing()
            .`when`(first).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
        assertThrows(IllegalStateException::class.java) { cache.restore() }
        cache.restore()
        verify(first, times(2)).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
        verify(second).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
    }

    @Test fun `servo delay begins only after the successful write returns`() {
        var now = 0L
        val motor = mock(Servo::class.java)
        val servo = PositionalServo(motor, { 150L }) { now }
        servo.confirmPosition(0.0)
        doThrow(IllegalStateException("interrupted")).doAnswer { now += 5_000_000; null }
            .`when`(motor).position = 0.25
        assertThrows(IllegalStateException::class.java) { servo.update(1.0) }
        assertNull(servo.lastIssued)
        servo.update(1.0)
        assertEquals(0.25, servo.lastIssued)
        now = 154_999_999
        servo.update(1.0)
        assertEquals(0.25, servo.lastIssued)
        now++
        servo.update(1.0)
        assertEquals(0.5, servo.lastIssued)
    }
}
