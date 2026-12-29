package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.junit.Test
import org.mockito.Mockito.*

class TurretHardwareTest {
    @Test fun `both servos follow the same direction at the quarter power limit by default`() {
        val map = mock(HardwareMap::class.java)
        val servos = listOf("turretLeft", "turretRight").map { name ->
            mock(CRServo::class.java).also { `when`(map.tryGet(CRServo::class.java, name)).thenReturn(it) }
        }
        val encoder = mock(DcMotorEx::class.java)
        `when`(map.tryGet(DcMotorEx::class.java, "intake1")).thenReturn(encoder)
        val turret = checkNotNull(TurretHardware.find(map))
        for (power in listOf(1.0, -1.0)) {
            turret.write(power, Tuning.turretLeftSign, Tuning.turretRightSign)
            servos.forEach { verify(it).power = power * 0.25 }
        }
    }
}
