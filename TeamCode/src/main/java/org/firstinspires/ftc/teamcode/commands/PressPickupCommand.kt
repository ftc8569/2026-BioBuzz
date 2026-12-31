package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import java.util.function.BooleanSupplier

/**
 * At a FLOWER or a wall: intake on and a light push forward, until the robot is [full] or [seconds] are
 * over. [deploy] lowers the flower descorer's bar at the start and raises it at the end.
 */
class PressPickupCommand(
    private val follower: Follower,
    private val intake: IntakeSubsystem,
    private val seconds: Double,
    private val pushPower: Double,
    private val nanoTime: () -> Long,
    private val full: BooleanSupplier,
    private val deploy: (Boolean) -> Unit = {},
) : Command() {
    private var startedAt = 0L
    override val isDone: Boolean get() = nanoTime() - startedAt >= seconds * 1e9 || full.asBoolean

    init {
        requires(follower, intake)
    }

    override fun start() {
        startedAt = nanoTime()
        deploy(true)
        intake.setPower(1.0)
        follower.manual(pushPower, 0.0, 0.0)
    }

    override fun stop(interrupted: Boolean) {
        deploy(false)
        var failure = attemptCleanup(null) { intake.setPower(0.0) }
        failure = attemptCleanup(failure, follower::stop)
        failure?.let { throw it }
    }
}
