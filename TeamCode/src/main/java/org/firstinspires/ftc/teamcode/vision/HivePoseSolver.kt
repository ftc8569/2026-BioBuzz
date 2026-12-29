package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.wrapAngle
import kotlin.math.*

data class TagObservation(val id: Int, val robotToTag: Transform3)

data class HivePoseEstimate(
    val robot: RobotPose,
    /** Rotation relative to the official CAD's initial HIVE position. */
    val redHiveAngleRadians: Double?,
    val blueHiveAngleRadians: Double?,
    val tagCount: Int,
    val residualMeters: Double
)

/** Each frame owns its fit and scratch buffers. Concurrent calls share only the immutable CAD model. */
class HivePoseSolver {
    fun solve(rawObservations: List<TagObservation>): HivePoseEstimate? {
        val tags = ArrayList<FitTag>(rawObservations.size)
        for (observation in rawObservations) {
            val nominal = HiveFieldModel.nominal(observation.id) ?: continue
            if (!observation.robotToTag.p.isFinite()) continue
            tags.add(FitTag(nominal, observation.robotToTag, HiveFieldModel.isRed(observation.id)))
        }
        return if (tags.isEmpty()) null else Fit(tags).solve(mayDropOutlier = true)
    }
}

private data class FitTag(val nominal: Transform3, val observed: Transform3, val red: Boolean)

/** Unknowns are robot x, y, heading, followed by one angle per visible HIVE (red first). */
private class Fit(private val tags: List<FitTag>) {
    private val red = tags.any { it.red }
    private val blue = tags.any { !it.red }
    private val blueIndex = if (red) 4 else 3
    private val size = if (red && blue) 5 else 4
    private val h = Array(size) { DoubleArray(size) }
    private val step = DoubleArray(size)
    private val candidate = DoubleArray(size)
    private val jacobian = Array(size) { DoubleArray(6) }
    private val residual = DoubleArray(6)
    private val shifted = DoubleArray(6)
    private val predicted = DoubleArray(9)
    private val model = DoubleArray(9)
    private val relative = DoubleArray(9)

    fun solve(mayDropOutlier: Boolean): HivePoseEstimate? {
        val first = tags.first()
        val inverse = first.observed.inverse()
        val x = DoubleArray(size)
        val best = DoubleArray(size)
        var bestCost = Double.POSITIVE_INFINITY
        for (r in 0..(if (red) 1 else 0)) for (b in (if (blue) 0 else 1)..1) {
            val rq = if (r == 0) 0.0 else 1.05
            val bq = if (b == 0) -1.05 else 0.0
            val initial = first.nominal.tipped(if (first.red) rq else bq) * inverse
            x[0] = initial.p.x
            x[1] = initial.p.y
            x[2] = initial.r.yaw()
            if (red) x[3] = rq
            if (blue) x[blueIndex] = bq
            val cost = optimize(x)
            if (cost < bestCost) {
                bestCost = cost
                x.copyInto(best)
            }
        }
        if (!bestCost.isFinite()) return null
        if (mayDropOutlier && tags.size >= 3) {
            var worst = -1
            var maxError = .15
            for (i in tags.indices) {
                evaluate(best, tags[i], residual)
                val error = sqrt(dot(residual, residual))
                if (error > maxError) {
                    maxError = error
                    worst = i
                }
            }
            if (worst >= 0) {
                val reduced = tags.filterIndexed { index, _ -> index != worst }
                Fit(reduced).solve(mayDropOutlier = false)?.let { return it }
            }
        }
        val rms = sqrt(bestCost / tags.size)
        if (!rms.isFinite() || rms > .18 || abs(best[0]) > 2.0 || abs(best[1]) > 2.0) return null
        return HivePoseEstimate(
            RobotPose(best[0], best[1], wrapAngle(best[2])),
            if (red) best[3] else null, if (blue) best[blueIndex] else null, tags.size, rms
        )
    }

    // The robot pose rotates only about Z. The nominal tag rotates about the HIVE's X pivot.
    // Write the two transformed matrices and their relative rotation in row-major order.
    private fun evaluate(x: DoubleArray, tag: FitTag, out: DoubleArray) {
        val angle = x[if (tag.red) 3 else blueIndex]
        val ch = cos(x[2])
        val sh = sin(x[2])
        val ct = cos(angle)
        val st = sin(angle)
        val p = tag.observed.p
        val q = tag.nominal.p
        val dz = q.z - PIVOT_HEIGHT
        out[0] = x[0] + (ch * p.x - sh * p.y) - q.x
        out[1] = x[1] + (sh * p.x + ch * p.y) - (ct * q.y - st * dz)
        out[2] = p.z - (PIVOT_HEIGHT + (st * q.y + ct * dz))
        val a = tag.observed.r
        val b = tag.nominal.r
        for (i in 0..2) {
            predicted[i] = ch * a[i] - sh * a[i + 3]
            predicted[i + 3] = sh * a[i] + ch * a[i + 3]
            predicted[i + 6] = a[i + 6]
            model[i] = b[i]
            model[i + 3] = ct * b[i + 3] - st * b[i + 6]
            model[i + 6] = st * b[i + 3] + ct * b[i + 6]
        }
        for (i in 0..2) for (j in 0..2) {
            relative[3 * i + j] = predicted[i] * model[j] + predicted[i + 3] * model[j + 3] +
                predicted[i + 6] * model[j + 6]
        }
        rotationLog(relative) { rx, ry, rz ->
            out[3] = .5 * rx
            out[4] = .5 * ry
            out[5] = .5 * rz
        }
    }

    private fun dot(a: DoubleArray, b: DoubleArray): Double {
        var sum = 0.0
        for (i in 0..5) sum += a[i] * b[i]
        return sum
    }

    private fun cost(x: DoubleArray): Double {
        var sum = 0.0
        for (i in tags.indices) {
            evaluate(x, tags[i], residual)
            val norm = sqrt(dot(residual, residual))
            sum += if (norm <= .1) norm * norm else .2 * norm - .01
        }
        return sum
    }

    private fun accumulate(x: DoubleArray, tag: FitTag) {
        evaluate(x, tag, residual)
        val norm = sqrt(dot(residual, residual))
        val weight = if (norm <= .1) 1.0 else .1 / norm
        // Translation enters the residual linearly. A tag depends on just two angles.
        jacobian[0][0] = 1.0
        jacobian[1][1] = 1.0
        val tip = if (tag.red) 3 else blueIndex
        for (j in 2 until size) {
            if (j != 2 && j != tip) {
                jacobian[j].fill(0.0)
                continue
            }
            val original = x[j]
            x[j] = original + 1e-5
            evaluate(x, tag, shifted)
            x[j] = original
            for (k in 0..5) jacobian[j][k] = (shifted[k] - residual[k]) / 1e-5
        }
        for (j in 0 until size) {
            step[j] -= weight * dot(jacobian[j], residual)
            for (k in 0..j) {
                h[j][k] += weight * dot(jacobian[j], jacobian[k])
                h[k][j] = h[j][k]
            }
        }
    }

    private fun optimize(x: DoubleArray): Double {
        var damping = 1e-3
        var cost = cost(x)
        repeat(35) {
            for (row in h) row.fill(0.0)
            step.fill(0.0)
            for (i in tags.indices) accumulate(x, tags[i])
            for (i in 0 until size) h[i][i] += damping
            if (!solveStep()) return cost
            var maxStep = 0.0
            for (i in 0 until size) {
                candidate[i] = x[i] + step[i]
                maxStep = maxOf(maxStep, abs(step[i]))
            }
            if (red) candidate[3] = candidate[3].coerceIn(-.20, 1.30)
            if (blue) candidate[blueIndex] = candidate[blueIndex].coerceIn(-1.30, .20)
            val next = cost(candidate)
            if (next < cost) {
                candidate.copyInto(x)
                cost = next
                damping = (damping / 3).coerceAtLeast(1e-8)
                if (maxStep < 1e-7) return cost
            } else {
                damping = (damping * 10).coerceAtMost(1e8)
            }
        }
        return cost
    }

    /** Solve the damped normal equations by pivoted Gauss-Jordan elimination in place. */
    private fun solveStep(): Boolean {
        for (i in 0 until size) {
            var pivot = i
            for (j in i + 1 until size) if (abs(h[j][i]) > abs(h[pivot][i])) pivot = j
            if (abs(h[pivot][i]) < 1e-12) return false
            val row = h[i]
            h[i] = h[pivot]
            h[pivot] = row
            val value = step[i]
            step[i] = step[pivot]
            step[pivot] = value
            val scale = h[i][i]
            for (k in i until size) h[i][k] /= scale
            step[i] /= scale
            for (j in 0 until size) {
                if (j == i) continue
                val factor = h[j][i]
                for (k in i until size) h[j][k] -= factor * h[i][k]
                step[j] -= factor * step[i]
            }
        }
        return true
    }
}
