package org.firstinspires.ftc.teamcode.commands

import dev.nextftc.core.commands.Command
import org.firstinspires.ftc.teamcode.commands.DeadlineCommand.Outcome
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class DeadlineCommandTest {
    private class Child : Command() {
        var done = false
        val calls = ArrayList<String>()
        override val isDone get() = done
        init { requires("drive") }
        override fun start() { calls.add("start") }
        override fun update() { calls.add("update") }
        override fun stop(interrupted: Boolean) { calls.add("stop $interrupted") }
    }

    private val child = Child()
    private var left = 5.0

    @Test fun `it runs its child to the end and stops it once`() {
        val command = DeadlineCommand(child, { left })
        assertEquals(setOf<Any>("drive"), command.requirements)
        assertFalse(command.isDone)
        command.start()
        command.update()
        assertFalse(command.isDone)
        child.done = true
        command.update()
        assertTrue(command.isDone)
        command.stop(false)
        assertEquals(listOf("start", "update", "update", "stop false"), child.calls)
        assertEquals(Outcome.DONE, command.outcome)
    }

    @Test fun `it interrupts its child when the time is up`() {
        val command = DeadlineCommand(child, { left })
        command.start()
        left = 0.0
        command.update()
        assertTrue(command.isDone)
        command.stop(false)
        assertEquals(listOf("start", "stop true"), child.calls)
        assertEquals(Outcome.CUT_SHORT, command.outcome)
    }

    @Test fun `it never starts a child that is not wanted or has no time`() {
        for (command in listOf(DeadlineCommand(child, { left }, { false }), DeadlineCommand(child, { 0.0 }))) {
            command.start()
            assertTrue(command.isDone)
            command.update()
            command.stop(false)
            assertEquals(Outcome.SKIPPED, command.outcome)
        }
        assertEquals(emptyList<String>(), child.calls)
    }

    @Test fun `stopping the routine interrupts the child`() {
        val command = DeadlineCommand(child, { left })
        command.start()
        command.stop(true)
        assertEquals(listOf("start", "stop true"), child.calls)
    }
}
