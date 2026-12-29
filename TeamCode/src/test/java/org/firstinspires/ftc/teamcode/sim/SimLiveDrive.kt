package org.firstinspires.ftc.teamcode.sim

import org.junit.Test
import org.junit.runner.RunWith
import org.junit.runners.BlockJUnit4ClassRunner
import org.junit.runners.model.FrameworkMethod

/** Has no tests at all unless SIM_DRIVE_S is set, so that the normal run does not list it as skipped. */
class OnlyWhenDriving(type: Class<*>) : BlockJUnit4ClassRunner(type) {
    override fun getChildren(): List<FrameworkMethod> = if (System.getenv("SIM_DRIVE_S") == null) emptyList() else super.getChildren()
}

/**
 * Stays up as a server for SIM_DRIVE_S seconds, so that a person can drive the match TeleOp from a
 * browser: tools/sim/drive.sh. SIM_DRIVE_PORT is the port (8569 by default).
 */
@RunWith(OnlyWhenDriving::class)
class SimLiveDrive {
    @Test fun drive() {
        val seconds = checkNotNull(System.getenv("SIM_DRIVE_S")?.toDoubleOrNull())
        val port = System.getenv("SIM_DRIVE_PORT")?.toInt() ?: 8569
        SimLiveServer(port).use {
            val until = System.nanoTime() + (seconds * 1e9).toLong()
            while (System.nanoTime() < until && it.failure == null) Thread.sleep(100)
            it.failure?.let { e -> throw AssertionError("The simulation stopped: $e", e) }
        }
    }
}
