package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.follower.Follower
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImplEx
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.junit.rules.ExternalResource
import org.mockito.MockedStatic
import org.mockito.Mockito.*

internal fun stubAutoFollower(factory: MockedStatic<Constants>, map: HardwareMap, follower: Follower) {
    factory.`when`<Follower> { Constants.create(eq(map) ?: map, any(Runnable::class.java) ?: Runnable {}, anyDouble()) }.thenAnswer { call ->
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

/** Use one centered calibration for a whole simulation suite, including parallel stress runs. */
class CenteredAutoShots : ExternalResource() {
    private val fields = AutoShotTuning::class.java.fields.filter { it.type == Double::class.javaPrimitiveType }
    private lateinit var targets: List<Double>

    public override fun before() {
        targets = fields.map { it.getDouble(null) }
        fields.forEach { it.setDouble(null, 0.0) }
    }

    public override fun after() {
        fields.zip(targets).forEach { (field, target) -> field.setDouble(null, target) }
    }
}

internal class AutoTurretFixture(map: HardwareMap, auto: GuardedAuto, installed: Boolean = true) : AutoCloseable {
    private val calibration = CenteredAutoShots()

    init {
        calibration.before()
        if (installed) {
            for (name in listOf("turretLeft", "turretRight")) {
                `when`(map.tryGet(Servo::class.java, name)).thenReturn(mock(ServoImplEx::class.java))
            }
        }
        auto.gamepad2 = Gamepad()
    }

    override fun close() = calibration.after()
}
