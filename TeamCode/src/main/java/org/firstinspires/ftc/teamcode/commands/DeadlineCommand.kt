package org.firstinspires.ftc.teamcode.commands

import dev.nextftc.core.commands.Command
import java.util.function.BooleanSupplier
import java.util.function.DoubleSupplier

/**
 * Runs [child] while there is time, then cuts it short so that the next step of the routine still
 * has its own time. Skips the child when it is not [wanted], or no time is left, at the start.
 */
class DeadlineCommand @JvmOverloads constructor(
    private val child: Command,
    /** Seconds the child still has; asked every loop. */
    private val remainingS: DoubleSupplier,
    private val wanted: BooleanSupplier = BooleanSupplier { true },
) : Command() {
    enum class Outcome(val label: String) {
        WAITING("waiting"), RUNNING("running"), SKIPPED("skipped"), CUT_SHORT("cut short to park"), DONE("done")
    }

    var outcome = Outcome.WAITING
        private set
    override val isDone: Boolean get() = outcome != Outcome.WAITING && outcome != Outcome.RUNNING

    init {
        addRequirements(child.requirements)
    }

    override fun start() {
        if (!wanted.asBoolean || remainingS.asDouble <= 0.0) {
            outcome = Outcome.SKIPPED
            return
        }
        outcome = Outcome.RUNNING
        child.start()
    }

    override fun update() {
        if (outcome != Outcome.RUNNING) return
        if (remainingS.asDouble <= 0.0) {
            outcome = Outcome.CUT_SHORT
            child.stop(true)
            return
        }
        child.update()
        if (child.isDone) {
            outcome = Outcome.DONE
            child.stop(false)
        }
    }

    override fun stop(interrupted: Boolean) {
        if (outcome != Outcome.RUNNING) return
        outcome = Outcome.CUT_SHORT
        child.stop(interrupted)
    }
}
