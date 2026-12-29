package org.firstinspires.ftc.teamcode.autos

import org.junit.Assert.assertEquals
import org.junit.Test

class GuardedAutoTest {
    @Test fun stoppingDuringInitCannotRearmOnStart() {
        val calls = mutableListOf<String>()
        val auto = object : GuardedAuto() {
            override fun initializeAuto() = stop()
            override fun startAuto() { calls += "start" }
            override fun updateAuto() { calls += "loop" }
            override fun releaseAuto() { calls += "release" }
        }
        auto.init()
        auto.start()
        auto.loop()
        auto.stop()
        assertEquals(listOf("release"), calls)
    }
}
