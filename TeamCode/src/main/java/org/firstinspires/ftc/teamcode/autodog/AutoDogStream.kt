package org.firstinspires.ftc.teamcode.autodog

import java.io.IOException
import java.io.OutputStream
import java.net.ServerSocket
import java.net.Socket
import java.nio.ByteBuffer
import java.util.Locale
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.TimeUnit

/**
 * The test stream: what the auto dog sees and decides, sent to a laptop over TCP so that a
 * run can be recorded and reviewed there (BioBuzzAutoDog: `python autodog_run.py watch`,
 * then `python -m autodog.review` and `python -m autodog.autotune`).
 *
 * One client at a time. Each message is one type byte, a 4-byte big-endian length, and the
 * payload: 'M' the meta JSON (once, after connecting), 'T' one tick as JSON, 'F' a 4-byte
 * frame number and a JPEG. Must match python/autodog/debugstream.py.
 *
 * Sending never blocks the OpMode loop: messages wait in a short queue, and they are
 * dropped when no laptop is connected or the Wi-Fi cannot keep up.
 */
class AutoDogStream(port: Int, private val meta: () -> String) : AutoCloseable {
    private val server = ServerSocket(port).apply { reuseAddress = true }
    private val queue = ArrayBlockingQueue<ByteArray>(120)
    @Volatile private var active: Socket? = null
    @Volatile private var running = true
    @Volatile var connected = false
        private set
    @Volatile var dropped = 0L
        private set
    val port: Int get() = server.localPort

    private val thread = Thread({ serve() }, "AutoDogStream").apply {
        isDaemon = true
        start()
    }

    private fun serve() {
        while (running) {
            val client: Socket = try {
                server.accept()
            } catch (e: IOException) {
                break
            }
            try {
                active = client
                if (!running) break
                client.tcpNoDelay = true
                val out: OutputStream = client.getOutputStream().buffered(1 shl 16)
                queue.clear()
                out.write(pack('M', meta().toByteArray()))
                out.flush()
                connected = true
                while (running) {
                    val message = queue.poll(200, TimeUnit.MILLISECONDS)
                    if (message != null) {
                        out.write(message)
                        if (queue.isEmpty()) out.flush()
                    } else {
                        out.flush() // also finds a closed connection while nothing is sent
                    }
                }
            } catch (e: IOException) {
                // The laptop went away: wait for the next one.
            } catch (e: InterruptedException) {
                break
            } finally {
                connected = false
                active = null
                try {
                    client.close()
                } catch (e: IOException) {
                }
            }
        }
    }

    private fun offer(message: ByteArray) {
        if (connected && !queue.offer(message)) dropped++
    }

    fun sendTick(json: String) {
        if (connected) offer(pack('T', json.toByteArray()))
    }

    fun sendFrame(seq: Long, jpeg: ByteArray) {
        if (!connected) return
        // Build header and payload together to avoid an extra copy of the JPEG.
        val message = ByteBuffer.allocate(9 + jpeg.size)
        message.put('F'.code.toByte()).putInt(4 + jpeg.size).putInt(seq.toInt()).put(jpeg)
        offer(message.array())
    }

    internal fun awaitStopped(timeoutMillis: Long): Boolean {
        thread.join(timeoutMillis)
        return !thread.isAlive
    }

    override fun close() {
        running = false
        try {
            server.close()
        } catch (e: IOException) {
        }
        try {
            active?.close()
        } catch (_: IOException) {
        }
        thread.interrupt()
        queue.clear()
    }

    companion object {
        const val DEFAULT_PORT = 8569

        fun pack(kind: Char, payload: ByteArray): ByteArray =
            ByteBuffer.allocate(5 + payload.size).put(kind.code.toByte()).putInt(payload.size).put(payload).array()
    }
}

/** The JSON of the test stream, written by hand: org.json is only a stub in unit tests. */
object StreamJson {
    fun num(v: Double, digits: Int = 4): String =
        if (v.isNaN() || v.isInfinite()) "null" else String.format(Locale.US, "%.${digits}f", v)

    fun str(c: Char?): String = if (c == null) "null" else "\"$c\""

    fun meta(intr: CameraIntrinsics, mount: CameraMount, upsideDown: Boolean, vision: AutoDogVision, tune: AutoDogTuning): String {
        val v = vision
        return "{\"source\":\"robot\",\"args\":{\"game\":\"biobuzz\",\"rotate_180\":$upsideDown}," +
            "\"intrinsics\":{\"fx\":${intr.fx},\"fy\":${intr.fy},\"cx\":${intr.cx},\"cy\":${intr.cy}," +
            "\"dist\":[${intr.dist.joinToString(",")}],\"width\":${intr.width},\"height\":${intr.height}}," +
            "\"mount\":{\"x\":${mount.x},\"y\":${mount.y},\"z\":${mount.z},\"pitch_rad\":${mount.pitchRad}," +
            "\"yaw_rad\":${mount.yawRad},\"roll_rad\":${mount.rollRad}}," +
            "\"vision\":{\"yellowHMin\":${v.yellowHMin},\"yellowHMax\":${v.yellowHMax},\"yellowSMin\":${v.yellowSMin}," +
            "\"yellowVMin\":${v.yellowVMin},\"yellowSatHMin\":${v.yellowSatHMin}," +
            "\"yellowSatSMin\":${v.yellowSatSMin},\"yellowPeakVMin\":${v.yellowPeakVMin},\"redHLowMax\":${v.redHLowMax}," +
            "\"redHHighMin\":${v.redHHighMin},\"redSMin\":${v.redSMin},\"redVMin\":${v.redVMin}," +
            "\"redPeakVMin\":${v.redPeakVMin},\"blueHMin\":${v.blueHMin},\"blueHMax\":${v.blueHMax}," +
            "\"blueSMin\":${v.blueSMin},\"blueVMin\":${v.blueVMin},\"bluePeakVMin\":${v.bluePeakVMin}," +
            "\"minAreaPx\":${v.minAreaPx},\"minFill\":${v.minFill},\"openPx\":${v.openPx},\"shrink\":${v.shrink}}," +
            "\"tuning\":{\"kTurn\":${tune.kTurn},\"kForward\":${tune.kForward},\"kStrafe\":${tune.kStrafe}," +
            "\"maxForward\":${tune.maxForward},\"maxStrafe\":${tune.maxStrafe},\"maxTurn\":${tune.maxTurn}," +
            "\"intakeOffset\":${tune.intakeOffset},\"captureLatencyS\":${tune.captureLatencyS}," +
            "\"gateField\":${tune.gateField}}}"
    }

    /** One tick, with the same field names as a laptop run log (python/autodog/runlog.py). */
    fun tick(
        frame: FrameBalls,
        pose: TrackerPose,
        result: TickResult?,
        tracker: BallTracker,
        balls: List<MapBall>,
        aim: Aim?,
        mode: ChaseMode,
        drive: String,
        power: DrivePower,
        fps: Double,
    ): String {
        val sb = StringBuilder(1024)
        sb.append("{\"n\":").append(frame.seq).append(",\"t\":").append(num(frame.t))
        sb.append(",\"pose\":[").append(num(pose.x)).append(',').append(num(pose.y)).append(',').append(num(pose.theta)).append(']')
        sb.append(",\"dets\":[")
        frame.detections.forEachIndexed { i, d ->
            if (i > 0) sb.append(',')
            val r = frame.blobs.getOrNull(i)?.radius ?: 0.0
            sb.append('[').append(num(d.u, 1)).append(',').append(num(d.v, 1)).append(',').append(str(d.color))
                .append(',').append(num(r, 1)).append(']')
        }
        sb.append("],\"accepted\":[")
        result?.accepted?.forEachIndexed { i, p ->
            if (i > 0) sb.append(',')
            sb.append('[').append(num(p.x)).append(',').append(num(p.y)).append(']')
        }
        sb.append("],\"rejected\":{")
        var first = true
        if (result != null) {
            for (why in Rejection.values()) {
                val n = result.rejected[why.ordinal]
                if (n == 0) continue
                if (!first) sb.append(',')
                first = false
                sb.append('"').append(why.name.lowercase(Locale.US)).append("\":").append(n)
            }
        }
        sb.append("},\"tracks\":[")
        tracker.tracks.forEachIndexed { i, tr ->
            if (i > 0) sb.append(',')
            sb.append("{\"id\":").append(tr.id).append(",\"x\":").append(num(tr.x[0])).append(",\"y\":").append(num(tr.x[1]))
                .append(",\"vx\":").append(num(tr.x[2])).append(",\"vy\":").append(num(tr.x[3]))
                .append(",\"color\":").append(str(tracker.colorOf(tr.id)))
                .append(",\"confirmed\":").append(tr.confirmed(tracker.cfg.confirmHits)).append('}')
        }
        sb.append("],\"target\":null,\"mode\":\"").append(mode.label).append("\",\"balls\":[")
        balls.forEachIndexed { i, b ->
            if (i > 0) sb.append(',')
            sb.append("{\"id\":").append(b.id).append(",\"x\":").append(num(b.x)).append(",\"y\":").append(num(b.y))
                .append(",\"color\":").append(str(b.color)).append(",\"live\":").append(b.live).append('}')
        }
        sb.append("],\"aim\":")
        if (aim == null) {
            sb.append("null")
        } else {
            sb.append("{\"kind\":\"").append(aim.kind).append("\",\"x\":").append(num(aim.x)).append(",\"y\":").append(num(aim.y))
                .append(",\"dist\":").append(num(aim.distance, 3)).append(",\"ball\":").append(aim.ballId)
                .append(",\"count\":").append(aim.count).append(",\"color\":").append(str(aim.color))
                .append(",\"members\":[").append(aim.members.joinToString(",")).append("]}")
        }
        sb.append(",\"drive\":\"").append(drive).append("\",\"cmd\":[").append(num(power.forward, 3)).append(',')
            .append(num(power.left, 3)).append(',').append(num(power.turn, 3)).append(']')
        sb.append(",\"latency_ms\":").append(num(1000 * frame.latencyS, 1))
            .append(",\"process_ms\":").append(num(frame.processMs, 1)).append(",\"fps\":").append(num(fps, 1)).append('}')
        return sb.toString()
    }
}
