package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.api.Paths
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.pedropathing.paths.interpolator.Interpolator

/**
 * The paths of the backup tip autos, from whatever pose they are given. Red's half, turned around the
 * field center for blue. The HIVE frame's bar is at x 46 to 48, y 51.3 to 90.2: a simulated 18 in robot
 * came no closer than 3.5 in (the garden trip from the rear wall), and 4.6 in on the main legs.
 *
 * The turret points to the robot's front and reaches 90 degrees to each side, so the robot launches with
 * its back to the audience wall, and at the rear wall with its front toward the alliance wall.
 */
internal class TipRoutes(blue: Boolean) {
    private val field = RouteGeometry(blue)
    private val reach = TipAutoTuning.flowerReach
    val start = field.pose(58.4934, TipAutoTuning.startY, 90.0)
    val rearLaunch = field.pose(TipAutoTuning.rearX, TipAutoTuning.rearY, 200.0)

    /** Tilted into the corner: square to the wall, the ball nearest the corner stays beside the intake. */
    private val gardenEnd = field.pose(12.2, 14.2, 255.0)
    private val gardenApproach = field.pose(16.3, 29.7)
    private val redFlowerEnd = field.pose(RED_FLOWER_X + reach, RED_FLOWER_Y, 180.0)
    private val redFlowerApproach = field.pose(RED_FLOWER_X + 25.3, RED_FLOWER_Y)
    private val rearFlowerEnd = field.pose(REAR_FLOWER_X, REAR_FLOWER_Y - reach, 90.0)
    private val rearFlowerApproach = field.pose(REAR_FLOWER_X, 114.0)
    private val parked = field.pose(12.0, 100.0, 180.0)

    fun garden(from: Pose) = path(from, field.pose(54.0, 8.0), gardenApproach, end = gardenEnd, turn = 0.2..0.8, byAllianceWall = true)

    fun redFlower(from: Pose) = path(from, field.pose(46.0, 16.0), redFlowerApproach, end = redFlowerEnd, turn = 0.2..0.8)

    fun gardenToRear(from: Pose) =
        path(from, gardenApproach, field.pose(42.0, 128.0), field.pose(6.0, 72.0), end = rearLaunch, turn = 0.2..0.8)

    fun redFlowerToRear(from: Pose) =
        path(from, field.pose(26.0, 47.4), field.pose(20.0, 116.0), field.pose(28.0, 94.0), end = rearLaunch, turn = 0.2..0.7)

    fun rearFlower(from: Pose) = path(from, field.pose(58.0, 130.0), rearFlowerApproach, end = rearFlowerEnd, turn = 0.2..0.8)

    fun backToLaunch(from: Pose) = path(from, rearFlowerApproach, field.pose(58.0, 130.0), end = rearLaunch, turn = 0.1..0.6)

    fun redFlowerFromRear(from: Pose) =
        path(from, field.pose(44.0, 108.0), field.pose(12.0, 116.0), redFlowerApproach, end = redFlowerEnd, turn = 0.0..0.7)

    fun gardenFromRear(from: Pose) =
        path(from, field.pose(38.0, 90.0), field.pose(32.0, 138.0), gardenApproach, end = gardenEnd, turn = 0.0..0.6)

    fun park(from: Pose) = path(from, field.pose(44.0, 118.0), end = parked, turn = 0.1..0.6)

    /** Turns in the given part of the path, clear of what stands at its ends. */
    private fun path(from: Pose, vararg controls: Pose, end: Pose, turn: ClosedFloatingPointRange<Double>, byAllianceWall: Boolean = false): Path {
        val turns = Interpolator.piecewise()
        if (turn.start > 0.0) turns.until(turn.start, Interpolator.constant(from.heading()))
        if (byAllianceWall) {
            // Nearly half a turn: never the other way round, where the turret would lose the HIVE.
            val wall = field.pose(0.0, 0.0, 180.0).heading()
            turns.until((turn.start + turn.endInclusive) / 2, Interpolator.linear(from.heading(), wall))
                .until(turn.endInclusive, Interpolator.linear(wall, end.heading()))
        } else turns.until(turn.endInclusive, Interpolator.linear(from.heading(), end.heading()))
        return Paths.curve(from, *controls, end).heading(turns.until(1.0, Interpolator.constant(end.heading())))
    }

    companion object {
        const val RED_FLOWER_X = 2.7
        const val RED_FLOWER_Y = 47.4
        const val REAR_FLOWER_X = 47.4
        const val REAR_FLOWER_Y = 138.8
    }
}
