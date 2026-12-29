package org.firstinspires.ftc.teamcode.hardware

import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Test

class OutputWritesTest {
    @Test
    fun `forced stop attempts every output after a device linkage error`() {
        val failure = NoSuchMethodError("motor driver method unavailable")
        val outputs = mutableListOf<Int>()

        val thrown = assertThrows(NoSuchMethodError::class.java) {
            outputWrites(force = true, count = 3) { index ->
                outputs.add(index)
                if (index == 0) throw failure
            }
        }

        assertSame(failure, thrown)
        assertEquals(listOf(0, 1, 2), outputs)
    }
}
