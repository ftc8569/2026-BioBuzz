package org.firstinspires.ftc.teamcode.autodog

import kotlin.math.max

/**
 * Constant-velocity Kalman filter for one ball, in tracker meters and seconds.
 * [x] and [p] are live, row-major storage. Use [predicted] for an independent
 * snapshot. Each track owns its correction workspace for the life of the track.
 */
class BallTrack(
    val id: Int,
    zx: Double,
    zy: Double,
    /** 2x2 measurement covariance [xx, xy, yx, yy] of the first detection. */
    r: DoubleArray,
    var t: Double,
    velocityVar: Double,
) {
    val x = doubleArrayOf(zx, zy, 0.0, 0.0)
    val p = doubleArrayOf(
        r[0], r[1], 0.0, 0.0,
        r[2], r[3], 0.0, 0.0,
        0.0, 0.0, velocityVar, 0.0,
        0.0, 0.0, 0.0, velocityVar,
    )
    private val gain = DoubleArray(8)
    private val left = DoubleArray(16)
    private val votes = linkedMapOf<Char, Int>()

    var hits = 1
        private set
    var framesUnseen = 0
    var ageFrames = 1
    var color: Char? = null
        private set

    internal fun vote(observed: Char?) {
        if (observed == null) return
        votes[observed] = (votes[observed] ?: 0) + 1
        // Insertion order breaks ties in favor of the first color seen.
        color = votes.maxByOrNull { it.value }?.key
    }

    fun confirmed(confirmHits: Int) = hits >= confirmHits
    val positionTrace: Double get() = p[0] + p[5]

    fun predicted(time: Double, accelSigma: Double): Pair<DoubleArray, DoubleArray> {
        val state = x.copyOf()
        val covariance = p.copyOf()
        if (time > t) advance(state, covariance, time - t, accelSigma)
        return state to covariance
    }

    fun predict(time: Double, accelSigma: Double) {
        if (time <= t) return
        advance(x, p, time - t, accelSigma)
        t = time
    }

    internal fun xAt(time: Double) = x[0] + max(0.0, time - t) * x[2]
    internal fun yAt(time: Double) = x[1] + max(0.0, time - t) * x[3]

    private fun advance(state: DoubleArray, cov: DoubleArray, dt: Double, accel: Double) {
        state[0] += dt * state[2]
        state[1] += dt * state[3]
        // F P F^T. F only adds velocity rows, then velocity columns, to position.
        for (i in 0 until 8) cov[i] += dt * cov[i + 8]
        for (row in 0 until 16 step 4) {
            cov[row] += dt * cov[row + 2]
            cov[row + 1] += dt * cov[row + 3]
        }
        val c = accel * accel * dt * dt
        val b = c * dt / 2
        val a = c * dt * dt / 4
        cov[0] += a
        cov[5] += a
        cov[2] += b
        cov[7] += b
        cov[8] += b
        cov[13] += b
        cov[10] += c
        cov[15] += c
    }

    /** Apply the four entries of (H P H^T + R)^-1 without allocating an array per candidate pair. */
    private inline fun <T> withInverse(r: DoubleArray, use: (Double, Double, Double, Double) -> T): T {
        val a = p[0] + r[0]
        val b = p[1] + r[1]
        val c = p[4] + r[2]
        val d = p[5] + r[3]
        val det = a * d - b * c
        return use(d / det, -b / det, -c / det, a / det)
    }

    fun mahalanobis2(zx: Double, zy: Double, r: DoubleArray): Double = withInverse(r) { a, b, c, d ->
        val dx = zx - x[0]
        val dy = zy - x[1]
        dx * (a * dx + b * dy) + dy * (c * dx + d * dy)
    }

    /** Joseph correction. H selects the first two coordinates, so K H has only two nonzero columns. */
    fun update(zx: Double, zy: Double, r: DoubleArray) {
        val dx = zx - x[0]
        val dy = zy - x[1]
        withInverse(r) { a, b, c, d ->
            for (i in 0..3) {
                val kx = a * p[i] + b * p[i + 4]
                val ky = c * p[i] + d * p[i + 4]
                gain[2 * i] = kx
                gain[2 * i + 1] = ky
                x[i] = x[i] + kx * dx + ky * dy
                // left = (I - K H) P
                for (j in 0..3) left[4 * i + j] = p[4 * i + j] - kx * p[j] - ky * p[4 + j]
            }
        }
        // P = left (I - K H)^T + K R K^T
        for (i in 0..3) {
            val krX = gain[2 * i] * r[0] + gain[2 * i + 1] * r[2]
            val krY = gain[2 * i] * r[1] + gain[2 * i + 1] * r[3]
            val row = 4 * i
            for (j in 0..3) {
                val kx = gain[2 * j]
                val ky = gain[2 * j + 1]
                val rotated = left[row + j] - left[row] * kx - left[row + 1] * ky
                p[row + j] = rotated + (krX * kx + krY * ky)
            }
        }
        hits++
        framesUnseen = 0
    }
}
