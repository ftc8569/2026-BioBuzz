package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.subsystems.FlywheelLqrConfig
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder

class FlywheelTrialCaptureTest {
    @get:Rule val temporary = TemporaryFolder()

    @Test fun `exports frozen settings and bounded frames to one published file`() {
        val settings = FlywheelTrialSettings(3240.25, 6.0, FlywheelLqrConfig(0.0024, 0.00015, 10.0, 3.0), 0.008)
        val start = 1_000_000_000L
        val trial = FlywheelTrialCapture(settings, start, capacity = 2)
        trial.append(start, 0.0, 1.0, 11.0, true, 15.0, 0.0, 0.020)
        trial.append(start + 20_000_000L, Double.NaN, 0.0, 12.0, false, 0.0, 0.0, 0.020)
        assertTrue(trial.full)

        val folder = temporary.newFolder()
        val file = trial.export(folder, FlywheelTrialEnd.BUFFER_FULL, start + 30_000_000L)
        val output = file.readText()
        assertArrayEquals(arrayOf(file), folder.listFiles())
        assertTrue(output.contains(""""target_rpm":3240.25,"duration_seconds":6.0,"trim_gain":0.008"""))
        assertTrue(output.contains(""""end":"BUFFER_FULL","stopped_seconds":0.03"""))
        assertTrue(output.contains("[0.0,0.0,1.0,11.0,true,15.0,0.0,0.02]"))
        assertTrue(output.contains("[0.02,null,0.0,12.0,false,0.0,0.0,0.02]"))
    }
}
