package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import com.pedropathing.paths.Path
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import java.util.function.BooleanSupplier

/** Start a Pedro path, optionally collecting for the lifetime of the path. */
class FollowPathCommand @JvmOverloads constructor(
    private val follower: Follower,
    private val path: Path,
    private val complete: BooleanSupplier,
    private val intake: IntakeSubsystem? = null,
    private val intakePower: Double = 0.0,
    private val beforeStart: Runnable = Runnable {}
) : Command() {
    override val isDone: Boolean get() = complete.asBoolean

    init {
        requires(follower)
        if (intake != null) requires(intake)
    }

    override fun start() {
        beforeStart.run()
        intake?.setPower(intakePower)
        follower.follow(path)
    }

    override fun stop(interrupted: Boolean) {
        var failure = attemptCleanup(null) { intake?.setPower(0.0) }
        if (interrupted) failure = attemptCleanup(failure) { follower.stop() }
        failure?.let { throw it }
    }
}
