package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzAuto
import java.util.function.LongSupplier

abstract class PreloadParkAuto(
    private val blue: Boolean, parking: Parking, nanoTime: LongSupplier
) : BioBuzzAuto(nanoTime) {
    enum class Parking { CLOSE, FAR }

    private val close = parking == Parking.CLOSE
    private val field = RouteGeometry(blue)

    override fun startingPose() = field.pose(58.4934, if (close) 6.6 else 9.0389, -90.0)

    override fun aimDegrees() = when {
        blue && close -> AutoShotTuning.blueCloseDegrees
        blue -> AutoShotTuning.blueFarDegrees
        close -> AutoShotTuning.redCloseDegrees
        else -> AutoShotTuning.redFarDegrees
    }

    override fun buildPath(start: Pose): Path {
        val bend = field.pose(10.3025, 9.6131)
        return if (close) field.curve(start, bend, field.pose(58.2467, 97.8414), end = field.pose(11.3267, 94.1791, 90.0))
        else field.curve(start, bend, field.pose(57.8311, 121.1131), end = field.pose(12.3656, 117.243, -90.0))
    }
}

@Autonomous(name = "RedPreloadParkClose")
class RedPreloadParkClose(clock: LongSupplier = LongSupplier(System::nanoTime)) :
    PreloadParkAuto(false, Parking.CLOSE, clock)

@Autonomous(name = "BluePreloadParkClose")
class BluePreloadParkClose(clock: LongSupplier = LongSupplier(System::nanoTime)) :
    PreloadParkAuto(true, Parking.CLOSE, clock)

@Autonomous(name = "RedPreloadParkFar")
class RedPreloadParkFar(clock: LongSupplier = LongSupplier(System::nanoTime)) :
    PreloadParkAuto(false, Parking.FAR, clock)

@Autonomous(name = "BluePreloadParkFar")
class BluePreloadParkFar(clock: LongSupplier = LongSupplier(System::nanoTime)) :
    PreloadParkAuto(true, Parking.FAR, clock)
