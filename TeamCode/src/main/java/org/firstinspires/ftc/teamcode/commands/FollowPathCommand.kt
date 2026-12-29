package org.firstinspires.ftc.teamcode.commands

import org.firstinspires.ftc.teamcode.wrapAngle
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import java.util.function.BooleanSupplier
import java.util.function.LongSupplier
import kotlin.math.abs

/** Start a Pedro path, optionally collecting for the lifetime of the path. */
class FollowPathCommand @JvmOverloads constructor(
    private val follower: Follower,
    private val path: Path,
    private val complete: BooleanSupplier,
    private val intake: IntakeSubsystem? = null,
    private val intakePower: Double = 0.0,
    private val beforeStart: Runnable = Runnable {},
    private val nanoTime: LongSupplier = LongSupplier(System::nanoTime),
    private val requireEndpoint: Boolean = false
) : Command() {
    private var started = 0L
    override var isDone = false
        private set

    init {
        requires(follower)
        if (intake != null) requires(intake)
    }

    override fun start() {
        isDone = false
        started = nanoTime.asLong
        beforeStart.run()
        intake?.setPower(intakePower)
        follower.follow(path)
    }

    override fun update() {
        if (isDone) return
        check(nanoTime.asLong - started < 8_000_000_000L) { "Pedro path timed out" }
        if (!complete.asBoolean) return
        if (requireEndpoint) {
            val actual = follower.pose()
            val expected = path.endPose()
            check(isNearPose(actual, expected, 3.0, 8.0)) {
                "Pedro stopped outside the expected path endpoint. Actual $actual, expected $expected"
            }
        }
        isDone = true
    }

    override fun stop(interrupted: Boolean) {
        var failure = attemptCleanup(null) { intake?.setPower(0.0) }
        if (interrupted) failure = attemptCleanup(failure) { follower.stop() }
        failure?.let { throw it }
    }
}

internal fun isNearPose(actual: Pose, expected: Pose, distanceInches: Double, headingDegrees: Double): Boolean {
    val dx = actual.x() - expected.x()
    val dy = actual.y() - expected.y()
    if (!(distanceInches >= 0.0 && dx * dx + dy * dy <= distanceInches * distanceInches)) return false
    val error = actual.heading() - expected.heading()
    val shortest = wrapAngle(error)
    return abs(shortest) <= Math.toRadians(headingDegrees)
}
