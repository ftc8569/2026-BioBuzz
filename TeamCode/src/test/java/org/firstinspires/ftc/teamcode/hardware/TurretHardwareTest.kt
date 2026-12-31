package org.firstinspires.ftc.teamcode.hardware

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning as Tuning
import org.junit.Test
import org.mockito.Mockito.*

class TurretHardwareTest {
    private val map = mock(HardwareMap::class.java)
    private val servos = listOf("turretLeft", "turretRight").map { name ->
        mock(ServoImplEx::class.java).also { `when`(map.tryGet(Servo::class.java, name)).thenReturn(it) }
    }

    private fun turret() = checkNotNull(TurretHardware.find(map))

    @Test fun `full PWM range and direct same-direction travel including both endpoints`() {
        val turret = turret()
        servos.forEach {
            verify(it).pwmRange = PwmControl.PwmRange(500.0, 2500.0)
            verify(it, never()).position = anyDouble()
        }
        for (position in listOf(0.0, 1.0, 0.5)) {
            turret.write(position, Tuning.turretLeftSign, Tuning.turretRightSign)
            servos.forEach { verify(it).position = position }
        }
    }

    @Test fun `reversal mirrors around center and stop releases both servos without commanding an endpoint`() {
        val turret = turret()
        turret.write(0.75, 1, -1)
        turret.stop()
        verify(servos[0]).position = 0.75
        verify(servos[1]).position = 0.25
        servos.forEach {
            verify(it).setPwmDisable()
            verify(it, never()).position = 0.0
        }
    }

    @Test fun `shutdown still disables the second channel when the first fails`() {
        val turret = turret()
        doThrow(IllegalStateException("left offline")).`when`(servos[0]).setPwmDisable()
        org.junit.Assert.assertThrows(IllegalStateException::class.java) { turret.stop() }
        verify(servos[1]).setPwmDisable()
    }

    @Test fun `invalid direction releases PWM and the same position is resent after recovery`() {
        val turret = turret()
        turret.write(0.5, 1, 1)
        turret.write(0.5, 1, 1)
        turret.write(1.0, 0, 1)
        turret.write(0.5, 1, 1)
        servos.forEach {
            verify(it).setPwmDisable()
            verify(it, never()).position = 1.0
            verify(it, times(2)).position = 0.5
        }
    }
}
