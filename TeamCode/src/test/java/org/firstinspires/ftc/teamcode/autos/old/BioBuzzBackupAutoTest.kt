package org.firstinspires.ftc.teamcode.autos.old

import com.pedropathing.follower.Follower
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.autos.stubAutoFollower
import org.firstinspires.ftc.teamcode.autos.stubAutoPinpoint
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.junit.Test
import org.mockito.Mockito.*

class BioBuzzBackupAutoTest {
    @Test
    fun `backup keeps updating Pedro park hold until Stop`() {
        val auto = BackupAutoRedLeft()
        val follower = mock(Follower::class.java)
        val hardware = mock(HardwareMap::class.java)
        stubAutoPinpoint(hardware)
        val hub = mock(LynxModule::class.java)
        `when`(hardware.getAll(LynxModule::class.java)).thenReturn(listOf(hub))
        `when`(hub.bulkCachingMode).thenReturn(LynxModule.BulkCachingMode.AUTO)
        `when`(follower.following()).thenReturn(false)
        auto.hardwareMap = hardware
        auto.telemetry = mock(Telemetry::class.java)

        mockStatic(Constants::class.java).use { factory ->
            stubAutoFollower(factory, hardware, follower)
            try {
                auto.init()
                auto.start()
                clearInvocations(follower)
                repeat(3) { auto.loop() }
                verify(follower, times(3)).update()
                verify(follower, never()).stop()
                verify(hub, never()).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
            } finally {
                auto.stop()
            }
            verify(follower).stop()
            verify(hub).bulkCachingMode = LynxModule.BulkCachingMode.AUTO
        }
    }
}
