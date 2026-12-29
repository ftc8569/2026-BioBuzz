package org.firstinspires.ftc.teamcode.vision

import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.hardware.limelightvision.LLResult
import com.bylazar.configurables.annotations.Configurable
import dev.frozenmilk.sinister.loading.Pinned
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledFuture
import java.util.concurrent.TimeUnit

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

data class FieldGyroSample(val yawDegrees: Double, val pitchDegrees: Double, val rollDegrees: Double,
                           val acquisitionMillis: Double)

data class SnapVisionFrame(
    val packet: SnapScriptPacket? = null,
    val captureMillis: Double? = null,
    val uncertaintyMillis: Double? = null,
    val receivedMillis: Double = 0.0,
    val status: String = "Waiting for Limelight"
)

/** All Limelight input writes run on a worker, never on the motor/control loop. */
class SnapScriptVision(private val camera: Limelight3A) {
    private val clock = SnapScriptBridge()
    private val worker = Executors.newSingleThreadScheduledExecutor { r -> Thread(r,"HIVE vision").apply { isDaemon=true } }
    private var task: ScheduledFuture<*>? = null
    @Volatile private var latest = SnapVisionFrame()
    @Volatile private var gyro: FieldGyroSample? = null
    @Volatile private var running = false
    private val inputs = SnapInputScheduler(clock)
    private var decodedResult: LLResult? = null
    private var decodedOutput = DoubleArray(0)
    private var lastNewFrame = Double.NaN
    private var lastAdvance = 0.0
    private var lastSentGyro: FieldGyroSample? = null
    private var lastCaptureLatency = 37.62
    private var selectedPipeline = 8

    fun start() {
        if (running) return
        selectedPipeline=HiveVisionTuning.pipeline
        camera.pipelineSwitch(selectedPipeline)
        camera.setPollRateHz(100)
        camera.start()
        running=true
        task=worker.scheduleWithFixedDelay({
            try { tick() } catch (e: Exception) {
                latest=SnapVisionFrame(status="Limelight: ${e.message ?: e.javaClass.simpleName}")
            }
        },0,10,TimeUnit.MILLISECONDS)
    }

    /** Opt-in for a future REV Hub adapter; yaw must be aligned with FIELD axes, not reset-to-zero gyro yaw. */
    fun setFieldOrientation(sample: FieldGyroSample?) {
        gyro = sample?.takeIf {
            it.yawDegrees.isFinite() && it.pitchDegrees.isFinite() &&
                it.rollDegrees.isFinite() && it.acquisitionMillis.isFinite()
        }
    }

    fun read(): SnapVisionFrame {
        val frame=latest
        val now=SnapScriptBridge.monotonicMillis()
        return if (frame.packet!=null && now-frame.receivedMillis>250) frame.copy(packet=null,captureMillis=null,status="Stale SnapScript frame") else frame
    }

    private fun normalInputs(now: Double): DoubleArray {
        val g=gyro
        return clock.orientationInput(g?.yawDegrees ?: 0.0,g?.pitchDegrees ?: 0.0,g?.rollDegrees ?: 0.0,
            g?.acquisitionMillis ?: now, now,lastCaptureLatency,g!=null)
    }

    private fun tick() {
        if (!running) return
        val now=SnapScriptBridge.monotonicMillis()
        val result=camera.latestResult ?: return
        if (result.pipelineIndex!=selectedPipeline) {
            latest=SnapVisionFrame(status="Select HIVE SnapScript pipeline $selectedPipeline")
            return
        }
        if (result !== decodedResult) {
            // The SDK reparses and pads PythonOut on every getter call.
            decodedOutput = result.pythonOutput // native isValid may be false for a valid SnapScript pose
            lastCaptureLatency = result.captureLatency.takeIf { it.isFinite() && it in 0.0..250.0 } ?: 37.62
            decodedResult = result
        }
        val out = decodedOutput
        inputs.update(out, now, { normalInputs(now) }) { camera.updatePythonInputs(it) }
        val isNew=out.size>=8 && out[7].isFinite() && out[7]!=lastNewFrame
        if (isNew) { lastNewFrame=out[7]; lastAdvance=now }
        if (out.size<8 || now-lastAdvance>250 || result.staleness>250) {
            latest=SnapVisionFrame(status="No fresh SnapScript output")
            return
        }
        if (out[0]!=-1.0 && clock.accept(out,now)) {
            val mount=HiveCameraMount.robotToCamera()
            val packet=SnapScriptPacket.decode(out,mount.p.x,mount.p.y,mount.r.yaw(),
                HiveVisionTuning.limelightHeadingDirection,
                Math.toRadians(HiveVisionTuning.limelightHeadingOffsetDegrees))
            val timestamp=clock.captureTime(out,lastCaptureLatency,now,2.0)
            val capture=timestamp.getOrNull(0)
            val uncertainty=timestamp.getOrNull(1)
            latest=SnapVisionFrame(packet,capture,uncertainty,now,
                if (packet==null) "No valid HIVE fit" else if (capture==null) "Tracking; clock synchronizing"
                else if (!HiveCameraMount.configured) "Tracking; camera XY offsets nominal" else "Tracking")
        }
        if (!inputs.waiting) {
            val sample=gyro
            if (sample!=lastSentGyro && camera.updatePythonInputs(normalInputs(now))) lastSentGyro=sample
        }
    }

    @Synchronized fun stop() {
        if (!running) return
        running=false
        task?.cancel(false)
        worker.execute {
            try { camera.updatePythonInputs(DoubleArray(13).apply { this[0]=1.0 }) }
            finally { camera.stop() }
        }
        worker.shutdown()
        latest=SnapVisionFrame(status="Stopped")
    }
}
