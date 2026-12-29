package org.firstinspires.ftc.teamcode.autodog

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.mockito.Mockito.mock
import org.mockito.Mockito.never
import org.mockito.Mockito.verify
import org.mockito.Mockito.`when`
import java.util.concurrent.TimeUnit

class CameraLockTest {
    private val exposure = mock(ExposureControl::class.java).also {
        `when`(it.isExposureSupported).thenReturn(true)
        `when`(it.isModeSupported(ExposureControl.Mode.Manual)).thenReturn(true)
        `when`(it.getExposure(TimeUnit.MICROSECONDS)).thenReturn(8000L)
        `when`(it.setMode(ExposureControl.Mode.Manual)).thenReturn(true)
        `when`(it.setExposure(org.mockito.ArgumentMatchers.anyLong(), org.mockito.ArgumentMatchers.any())).thenReturn(true)
    }
    private val gain = mock(GainControl::class.java).also {
        `when`(it.minGain).thenReturn(0)
        `when`(it.maxGain).thenReturn(100)
        `when`(it.gain).thenReturn(37)
        `when`(it.setGain(org.mockito.ArgumentMatchers.anyInt())).thenReturn(true)
    }
    private val white = mock(WhiteBalanceControl::class.java).also {
        `when`(it.whiteBalanceTemperature).thenReturn(4600)
        `when`(it.setMode(WhiteBalanceControl.Mode.MANUAL)).thenReturn(true)
        `when`(it.setWhiteBalanceTemperature(org.mockito.ArgumentMatchers.anyInt())).thenReturn(true)
    }

    @Test
    fun `it freezes what the camera chose, after the stream has settled`() {
        var streaming = false
        val lock = CameraLock({ CameraLockSettings() }, { streaming }, { exposure }, { gain }, { white })
        lock.update(0.0)
        assertEquals("waiting for the camera", lock.status)
        streaming = true
        lock.update(10.0)
        lock.update(11.0)
        assertFalse(lock.locked)
        verify(exposure, never()).setMode(ExposureControl.Mode.Manual)
        lock.update(11.6)
        assertTrue(lock.locked)
        verify(exposure).setExposure(8000L, TimeUnit.MICROSECONDS)
        verify(gain).setGain(37)
        verify(white).setWhiteBalanceTemperature(4600)
        assertEquals("exposure 8.0 ms, gain 37, white balance 4600 K", lock.status)
    }

    @Test
    fun `given values win over what the camera chose`() {
        val lock = CameraLock(
            { CameraLockSettings(settleS = 0.0, exposureMs = 4.0, gain = 60, whiteBalanceK = 5200) },
            { true }, { exposure }, { gain }, { white })
        lock.update(0.0)
        lock.update(0.1)
        verify(exposure).setExposure(4000L, TimeUnit.MICROSECONDS)
        verify(gain).setGain(60)
        verify(white).setWhiteBalanceTemperature(5200)
    }

    @Test
    fun `a camera without the controls is left alone and says so`() {
        val lock = CameraLock({ CameraLockSettings(settleS = 0.0) }, { true }, { null }, { null }, { null })
        lock.update(0.0)
        lock.update(0.1)
        assertEquals("exposure not lockable, gain not lockable, white balance not lockable", lock.status)
    }

    @Test
    fun `switched off, nothing is touched`() {
        val lock = CameraLock({ CameraLockSettings(enabled = false) }, { true }, { exposure }, { gain }, { white })
        lock.update(0.0)
        lock.update(5.0)
        assertFalse(lock.locked)
        verify(exposure, never()).setMode(ExposureControl.Mode.Manual)
    }

    @Test
    fun `re-enabling lock requires one uninterrupted settling period`() {
        var enabled = true
        var reads = 0
        val lock = CameraLock({
            reads++
            CameraLockSettings(enabled = enabled)
        }, { true }, { exposure }, { gain }, { white })
        lock.update(1.0)
        enabled = false
        lock.update(2.0)
        enabled = true
        lock.update(5.0)
        assertFalse(lock.locked)
        lock.update(6.5)
        assertTrue(lock.locked)
        lock.update(7.0)
        assertEquals(4, reads)
    }
}
