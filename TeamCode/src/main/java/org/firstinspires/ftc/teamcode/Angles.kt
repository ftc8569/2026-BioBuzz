package org.firstinspires.ftc.teamcode

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/** Signed shortest turn. Bounded work even for corrupt or unwrapped sensor headings. */
internal fun wrapAngle(radians: Double): Double =
    if (abs(radians) <= Math.PI) radians else atan2(sin(radians), cos(radians))
