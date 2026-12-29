package org.firstinspires.ftc.teamcode.pedro.procedures

import com.pedropathing.tuning.autotune.Display
import com.pedropathing.tuning.autotune.Display.FourWheelBot.Wheel
import com.pedropathing.tuning.autotune.DisplayName
import com.pedropathing.tuning.autotune.Procedure
import com.pedropathing.tuning.autotune.TuningOpMode

internal enum class Direction {
    @DisplayName("Forward") FORWARD,
    @DisplayName("Reversed") REVERSE
}

/** One ordering for the diagram, motor tests, result rows and exported Java. */
internal enum class WheelPosition(val wheel: Wheel, val label: String, val property: String) {
    FRONT_LEFT(Wheel.FRONT_LEFT, "Front Left", "frontLeft"),
    FRONT_RIGHT(Wheel.FRONT_RIGHT, "Front Right", "frontRight"),
    BACK_LEFT(Wheel.BACK_LEFT, "Back Left", "backLeft"),
    BACK_RIGHT(Wheel.BACK_RIGHT, "Back Right", "backRight")
}

internal fun javaHardwareName(name: String): String = buildString {
    append('"')
    for (c in name) when (c) {
        '\\', '"' -> append('\\').append(c)
        '\n' -> append("\\n")
        '\r' -> append("\\r")
        else -> append(c)
    }
    append('"')
}

internal fun mecanumConfigCode(names: List<String>, directions: List<Direction>): String = buildString {
    appendLine("public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {")
    for (position in WheelPosition.entries) {
        val name = javaHardwareName(names[position.ordinal])
        appendLine("    c.${position.property}Name.set($name);")
    }
    for (position in WheelPosition.entries) {
        val direction = directions[position.ordinal]
        appendLine("    c.${position.property}Direction.set(DcMotorSimple.Direction.$direction);")
    }
    append("});")
}

class MecanumTuner : Procedure("Mecanum Tuner", "A procedure to find the directions of mecanum wheels.") {
    @Throws(InterruptedException::class)
    override fun run() {
        val form = inputs("Mecanum Motor Names", "Enter the names in HardwareMap of your drivetrain motors.")
        val fields = WheelPosition.entries.map { form.s("${it.label} Name") }
        awaitInputs(form)
        val names = fields.map { it.get() }
        confirmation("Motor Directions", "Each drivetrain motor will spin, one at a time. After each one, " +
            "you will enter whether it spun forward or reversed. You may use the interactive diagram " +
            "to see which wheel should be spinning and which direction is forward.")
        val directions = WheelPosition.entries.map { testMotor(it, names[it.ordinal]) }

        for (p in WheelPosition.entries) result("${p.property}Name", names[p.ordinal])
        for (p in WheelPosition.entries) result("${p.property}Direction", directions[p.ordinal])
        code(Language.JAVA, mecanumConfigCode(names, directions))
    }

    private fun testMotor(position: WheelPosition, hardwareName: String): Direction {
        val label = position.label.lowercase()
        var correct = false
        var direction: Direction? = null
        withDisplay(Display.fourWheelBot(position.wheel, false)) {
            runOpMode(SpinMotor(position.label, hardwareName))
            val form = inputs(position.label, "Determine the $label motor direction.")
            val spun = form.b("Did the $label motor spin?").withDefault(true)
            val observed = form.e("Which way did the motor spin?", Direction::class.java)
            awaitInputs(form)
            correct = spun.get()
            direction = observed.get()
        }
        if (!correct) abort("The wrong motor spun. Check that your motors are plugged into the correct " +
            "ports, and that they are configured correctly. Then, try again.")
        return checkNotNull(direction)
    }
}

internal class SpinMotor(displayName: String, private val hardwareName: String) : TuningOpMode<Void?>(
    displayName,
    "The ${displayName.lowercase()} motor will spin. The interactive diagram shows which way is forward. " +
        "Click stop when you know if it is spinning forward or reversed.",
    true
) {
    override fun runTuningOpMode(): Void? {
        val motor = hardwareMap.dcMotor.get(hardwareName)
        waitForStart()
        try {
            if (!isStopRequested) motor.power = 0.5
            while (opModeIsActive()) idle()
        } finally {
            motor.power = 0.0
        }
        return null
    }
}
