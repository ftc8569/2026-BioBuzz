package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.follower.Follower
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorController
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.teleop.controls.MatchTeleOpTuning
import org.mockito.MockedStatic
import org.mockito.Mockito.*

internal fun stubAutoFollower(factory: MockedStatic<Constants>, map: HardwareMap, follower: Follower) {
    factory.`when`<Follower> { Constants.create(eq(map), any(Runnable::class.java)) }.thenAnswer { call ->
        val sampleCheck = call.getArgument<Runnable>(1)
        doAnswer { sampleCheck.run(); null }.`when`(follower).update()
        follower
    }
}

internal fun stubAutoPinpoint(map: HardwareMap): GoBildaPinpointDriver {
    val pinpoint = mock(GoBildaPinpointDriver::class.java)
    `when`(map.get(GoBildaPinpointDriver::class.java, "pinpoint")).thenReturn(pinpoint)
    `when`(pinpoint.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.READY)
    return pinpoint
}

internal class AutoTurretFixture(map: HardwareMap, private val auto: GuardedAuto) : AutoCloseable {
    private val fields = AutoShotTuning::class.java.fields.filter { it.type == Double::class.javaPrimitiveType }
    private val targets = fields.map { it.getDouble(null) }
    private val ticksPerTurn = MatchTeleOpTuning.turretTicksPerTurn
    val encoder = mock(DcMotorController::class.java)

    init {
        MatchTeleOpTuning.turretTicksPerTurn = 360.0
        fields.forEach { it.setDouble(null, 0.0) }
        val motor = mock(DcMotorEx::class.java)
        `when`(motor.controller).thenReturn(encoder)
        `when`(map.tryGet(DcMotorEx::class.java, "intake1")).thenReturn(motor)
        for (name in listOf("turretLeft", "turretRight")) {
            `when`(map.tryGet(CRServo::class.java, name)).thenReturn(mock(CRServo::class.java))
        }
        auto.gamepad2 = Gamepad()
    }

    fun reference() {
        auto.gamepad2.x = true
        auto.init_loop()
        auto.gamepad2.x = false
        auto.init_loop()
    }

    override fun close() {
        MatchTeleOpTuning.turretTicksPerTurn = ticksPerTurn
        fields.zip(targets).forEach { (field, target) -> field.setDouble(null, target) }
    }
}
