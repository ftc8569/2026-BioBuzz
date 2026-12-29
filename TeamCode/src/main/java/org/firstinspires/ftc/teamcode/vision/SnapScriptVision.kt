package org.firstinspires.ftc.teamcode.vision

import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.hardware.limelightvision.LLResult
import com.bylazar.configurables.annotations.Configurable
import dev.frozenmilk.sinister.loading.Pinned
import java.util.concurrent.ExecutionException
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledFuture
import java.util.concurrent.TimeUnit
import java.util.concurrent.TimeoutException

@Configurable @Pinned
class HiveVisionTuning {
    @Pinned companion object {
        @JvmField @Volatile var pipeline = 8
        @JvmField @Volatile var fusionGain = 0.15
        // Native vision heading decreases on a physical left/CCW turn on this mount.
        @JvmField @Volatile var limelightHeadingDirection = -1.0
        // Native heading calibration: +90 made the reported quarter-turn error a half-turn.
        @JvmField @Volatile var limelightHeadingOffsetDegrees = -90.0
        // Field pose of Pedro's zero, in the same center-origin axes as vision.
        @JvmField @Volatile var odometryStartXInches = 0.0
        @JvmField @Volatile var odometryStartYInches = 0.0
        @JvmField @Volatile var odometryStartHeadingDegrees = 0.0
        @JvmField @Volatile var maxClockUncertaintyMs = 50.0
        @JvmField @Volatile var maxPositionErrorMeters = 0.30
        @JvmField @Volatile var maxHeadingErrorDegrees = 10.0
    }
}

data class FieldGyroSample(
    val yawDegrees: Double, val pitchDegrees: Double, val rollDegrees: Double, val acquisitionMillis: Double
) {
    internal fun valid() = yawDegrees.isFinite() && pitchDegrees.isFinite() &&
        rollDegrees.isFinite() && acquisitionMillis.isFinite()
}

data class SnapVisionFrame(
    val packet: SnapScriptPacket? = null,
    val captureMillis: Double? = null,
    val uncertaintyMillis: Double? = null,
    val receivedMillis: Double = 0.0,
    val status: String = "Waiting for Limelight"
) {
    // The faster control loop may process this same frame several times.
    internal val timedPose = if (packet != null && captureMillis != null && uncertaintyMillis != null) {
        TimedVisionPose(packet.robot, captureMillis, packet.cameraEntryMillis, uncertaintyMillis, receivedMillis)
    } else null

    internal fun at(now: Double) = if (packet != null && now - receivedMillis > 250.0) {
        copy(packet = null, captureMillis = null, status = "Stale SnapScript frame")
    } else this
}

/** All protocol state belongs to the camera worker. A null return retains the prior snapshot. */
internal class SnapScriptReader(private val send: (DoubleArray) -> Boolean) {
    private val clock = SnapScriptBridge()
    private val inputs = SnapInputScheduler(clock)
    private var lastEntry = Double.NaN
    private var advanced = 0.0
    private var sentGyro: FieldGyroSample? = null

    fun process(
        out: DoubleArray, now: Double, age: Long, captureLatency: Double, gyro: FieldGyroSample?
    ): SnapVisionFrame? {
        val latency = captureLatency.takeIf { it in 0.0..250.0 } ?: 37.62
        fun normal() = clock.orientationInput(
            gyro?.yawDegrees ?: 0.0, gyro?.pitchDegrees ?: 0.0, gyro?.rollDegrees ?: 0.0,
            gyro?.acquisitionMillis ?: now, now, latency, gyro != null
        )
        inputs.update(out, now, { normal() }, send)
        if (out.size >= 8 && out[7].isFinite() && out[7] != lastEntry) {
            lastEntry = out[7]
            advanced = now
        }
        if (out.size < 8 || now - advanced > 250.0 || age > 250) {
            return SnapVisionFrame(status = "No fresh SnapScript output")
        }
        val frame = if (out[0] != -1.0 && clock.accept(out, now)) decode(out, latency, now) else null
        if (!inputs.waiting && gyro != sentGyro && send(normal())) sentGyro = gyro
        return frame
    }

    private fun decode(out: DoubleArray, latency: Double, now: Double): SnapVisionFrame {
        val mount = HiveCameraMount.robotToCamera()
        val packet = SnapScriptPacket.decode(
            out, mount.p.x, mount.p.y, mount.r.yaw(), HiveVisionTuning.limelightHeadingDirection,
            Math.toRadians(HiveVisionTuning.limelightHeadingOffsetDegrees)
        )
        val stamp = clock.captureTime(out, latency, now, 2.0)
        val status = when {
            packet == null -> "No valid HIVE fit"
            stamp.isEmpty() -> "Tracking; clock synchronizing"
            !HiveCameraMount.configured -> "Tracking; camera XY offsets nominal"
            else -> "Tracking"
        }
        return SnapVisionFrame(packet, stamp.getOrNull(0), stamp.getOrNull(1), now, status)
    }
}

/**
 * The worker owns every SnapScript write. A camera write can block for 15 seconds, so no lock is
 * held across one, and Stop waits only briefly. The SDK restarts the app if Stop takes about 1 s.
 */
class SnapScriptVision(private val camera: Limelight3A) {
    private val worker = Executors.newSingleThreadScheduledExecutor { r ->
        Thread(r, "HIVE vision").apply { isDaemon = true }
    }
    private val reader = SnapScriptReader { camera.updatePythonInputs(it) }
    private var task: ScheduledFuture<*>? = null
    @Volatile private var latest = SnapVisionFrame()
    @Volatile private var gyro: FieldGyroSample? = null
    @Volatile private var running = false
    private var decodedResult: LLResult? = null
    private var decodedOutput = DoubleArray(0)
    private var latency = 37.62
    private var selectedPipeline = 8

    @Synchronized fun start() {
        if (running) return
        selectedPipeline = HiveVisionTuning.pipeline
        camera.pipelineSwitch(selectedPipeline)
        camera.setPollRateHz(100)
        camera.start()
        running = true
        task = worker.scheduleWithFixedDelay(::poll, 0, 10, TimeUnit.MILLISECONDS)
    }

    /** Only send gyro samples already aligned with the field axes. */
    fun setFieldOrientation(sample: FieldGyroSample?) {
        gyro = sample?.takeIf(FieldGyroSample::valid)
    }

    fun read() = latest.at(SnapScriptBridge.monotonicMillis())

    private fun poll() {
        if (!running) return
        val frame = try {
            val now = SnapScriptBridge.monotonicMillis()
            val result = camera.latestResult ?: return
            if (result.pipelineIndex != selectedPipeline) {
                SnapVisionFrame(status = "Select HIVE SnapScript pipeline $selectedPipeline")
            } else {
                if (result !== decodedResult) {
                    // The SDK reparses and pads PythonOut on every getter call.
                    decodedOutput = result.pythonOutput
                    latency = result.captureLatency
                    decodedResult = result
                }
                reader.process(decodedOutput, now, result.staleness, latency, gyro) ?: return
            }
        } catch (e: Exception) {
            SnapVisionFrame(status = "Limelight: ${e.message ?: e.javaClass.simpleName}")
        }
        // A write that returns after Stop must not replace the stopped state.
        synchronized(this) { if (running) latest = frame }
    }

    @Synchronized fun stop() {
        if (!running) return
        running = false
        task?.cancel(false)
        latest = SnapVisionFrame(status = "Stopped")
        val clearing = worker.submit {
            camera.updatePythonInputs(DoubleArray(13).apply { this[0] = 1.0 })
        }
        worker.shutdown()
        try {
            clearing.get(STOP_WAIT_MILLIS, TimeUnit.MILLISECONDS)
        } catch (_: TimeoutException) {
            // Drop a queued write. One already in flight ends by itself and never touches the
            // camera's lifecycle, so it cannot stop the next OpMode's session.
            clearing.cancel(false)
        } catch (_: InterruptedException) {
            clearing.cancel(false)
            Thread.currentThread().interrupt()
        } catch (failure: ExecutionException) {
            throw failure.cause ?: failure
        } finally {
            camera.stop()
        }
    }

    private companion object {
        const val STOP_WAIT_MILLIS = 250L
    }
}
