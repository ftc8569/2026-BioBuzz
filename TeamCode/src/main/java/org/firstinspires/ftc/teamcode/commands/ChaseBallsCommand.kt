package org.firstinspires.ftc.teamcode.commands

import com.pedropathing.follower.Follower
import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.ChaseController
import org.firstinspires.ftc.teamcode.autodog.ChaseEnd
import org.firstinspires.ftc.teamcode.autodog.ChaseEyes
import org.firstinspires.ftc.teamcode.autodog.ChaseLimits
import org.firstinspires.ftc.teamcode.autodog.ChaseSession
import org.firstinspires.ftc.teamcode.autodog.DrivePower
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem
import java.util.function.DoubleSupplier

/**
 * The auto dog as one step of a routine: chase balls with the intake on until a limit is reached.
 *
 * It requires the follower and the intake, as FollowPathCommand does, so a path and a chase
 * can never both hold the drivetrain. It does not follow a Pedro path: the chase controller
 * steers at a point that moves with every camera frame, and a path rebuilt every frame would
 * make the follower start over each time. Instead it puts the follower in its manual mode and
 * hands it forward, left and turn powers each loop (`Follower.manual`). The auto's own
 * `follower.update()` writes them to the motors on the next loop, through the same drivetrain
 * object the paths use. On the way out it puts the follower in its idle mode (`Follower.stop`),
 * from which the next `follow(path)` starts cleanly.
 *
 * It ends when the time budget is used up, enough balls were collected, there was nothing to
 * chase for a while, or the robot left its area (see ChaseLimits). [why] says which.
 */
class ChaseBallsCommand @JvmOverloads constructor(
    private val follower: Follower,
    private val intake: IntakeSubsystem,
    private val eyes: ChaseEyes,
    private val limits: ChaseLimits,
    private val nanoTime: () -> Long = System::nanoTime,
    /** Seconds this chase may take, asked when it starts. Default: the budget of the limits. */
    private val budgetS: DoubleSupplier = DoubleSupplier { limits.budgetS },
) : Command() {
    private val chase = ChaseController()
    private var session: ChaseSession? = null
    private var halted = false

    /** True from start until the chase has ended. */
    var active = false
        private set
    var power = DrivePower.STOP
        private set
    /** True once there was a ball to drive at, so there may be something to launch. */
    var chased = false
        private set
    val why: ChaseEnd get() = session?.end ?: ChaseEnd.RUNNING
    val collected: Int get() = session?.pickups?.collected ?: 0
    override val isDone: Boolean get() = session?.running == false

    init {
        requires(follower, intake)
    }

    override fun start() {
        val s = ChaseSession(limits, budgetS.asDouble)
        session = s
        s.start(nanoTime() / 1e9)
        power = DrivePower.STOP
        halted = false
        chased = false
        active = s.running
        // The follower may still be holding the end of a path. From here it only passes powers on.
        if (active) follower.manual(0.0, 0.0, 0.0) else halt()
    }

    override fun update() {
        val s = session ?: return
        if (!s.running) return
        val now = nanoTime() / 1e9
        val look = eyes.look(now)
        if (s.step(now, look.x, look.y, look.aim != null, look.balls) != ChaseEnd.RUNNING) {
            halt()
            return
        }
        val tune = AutoDogTuning
        chase.kTurn = tune.kTurn
        chase.kForward = tune.kForward
        chase.kStrafe = tune.kStrafe
        chase.maxForward = tune.maxForward
        chase.maxStrafe = tune.maxStrafe
        chase.maxTurn = tune.maxTurn
        chase.intakeOffset = tune.intakeOffset
        val aim = look.aim
        if (aim != null) chased = true
        // Nothing to chase: turn on the spot to look around, which cannot leave the area.
        power = if (aim != null) chase.compute(look.x, look.y, look.theta, aim.x, aim.y)
            else DrivePower(0.0, 0.0, limits.searchTurn)
        // Pedro's DrivePowers are forward, strafe to the left and counterclockwise turn: the chase controller's own.
        follower.manual(power.forward, power.left, power.turn)
        intake.setPower(tune.intakePower)
    }

    // A chase that ended by itself has stopped everything already; one that is cut short has not.
    override fun stop(interrupted: Boolean) {
        if (!halted) halt()
    }

    /** Stops the drive and the intake, each even if the other throws, and frees the follower for a path. */
    private fun halt() {
        active = false
        power = DrivePower.STOP
        var failure = attemptCleanup(null) { follower.stop() }
        // follower.stop() only takes effect at the next follower.update(); write the zero now as well.
        failure = attemptCleanup(failure) { follower.drivetrain?.stop() }
        failure = attemptCleanup(failure) { intake.forceStop() }
        failure?.let { throw it }
        halted = true
    }
}
