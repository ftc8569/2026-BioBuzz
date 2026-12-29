package org.firstinspires.ftc.teamcode.autos

import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path

/** Pedro coordinates are inches. Rotate the exported red path around the field center for blue. */
internal class RouteGeometry(private val blue: Boolean) {
    private val degrees = PoseFactory.degrees()

    fun pose(x: Double, y: Double, heading: Double = 0.0): Pose =
        if (blue) degrees.of(141.5 - x, 141.5 - y, heading + 180.0) else degrees.of(x, y, heading)

    fun curve(start: Pose, vararg controls: Pose, end: Pose): Path =
        Paths.curve(start, *controls, end).linear(start, end)
}

internal class CollectionRoute(blue: Boolean) {
    private val field = RouteGeometry(blue)
    val start = field.pose(58.4934, 9.0389, -90.0)
    private val pickup = field.pose(13.5, 13.5, -165.0)
    private val bend = field.pose(34.0, 22.0)
    val second = field.pose(58.5, 12.0, -90.0)
    val collect = field.curve(start, bend, end = pickup)
    val returnToShot = field.curve(pickup, bend, end = second)
    // Turn into the lane between the bar and the side wall before crossing toward the loading zone.
    val park = field.curve(second, field.pose(26.0, 18.0), field.pose(21.0, 45.0), field.pose(21.0, 94.0),
        end = field.pose(14.5, 108.0, 4.3906))
}
