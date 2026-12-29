package org.firstinspires.ftc.teamcode.sim

import java.io.IOException
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.net.URLDecoder
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import kotlin.concurrent.thread

/**
 * The match TeleOp on a simulated robot, in real time, and the web page that drives it
 * (src/test/resources/sim/live.html). It listens on the loopback address only, so nobody else on the
 * network can reach it. [port] 0 takes any free port, see [port]. Closing it stops the simulation
 * and the server and waits for both. SimLiveDrive starts it for tools/sim/drive.sh and
 * SimLivePageTest checks every answer it gives.
 */
class SimLiveServer(port: Int = 0) : AutoCloseable {
    private class Page(
        @Volatile var gamepads: Map<String, Double> = emptyMap(),
        @Volatile var meta: String? = null,
        @Volatile var state: String? = null,
        /** Set by a browser that asked for a restart; the simulation counts it down when it has restarted. */
        @Volatile var restart: CountDownLatch? = null,
    )

    private val page = Page()
    private val html = checkNotNull(SimLiveServer::class.java.getResource("/sim/live.html")).readBytes()
    private val server = ServerSocket(port, 50, InetAddress.getLoopbackAddress())
    @Volatile private var closed = false
    private val accepting: Thread
    private val simulation: Thread

    /** What stopped the simulation before it was closed, if anything. The page then answers 503. */
    @Volatile var failure: Throwable? = null; private set
    val port get() = server.localPort
    val isClosed get() = server.isClosed

    init {
        nu.pattern.OpenCV.loadLocally()
        accepting = thread(isDaemon = true, name = "SimLive server") { serve() }
        simulation = thread(isDaemon = true, name = "SimLive simulation") {
            try {
                while (!closed) session()
            } catch (e: Throwable) {
                failure = e
            }
        }
    }

    override fun close() {
        closed = true
        server.close()
        // A browser that waits for a restart is told it did not happen.
        synchronized(page) { page.restart?.countDown() }
        accepting.join(10_000)
        simulation.join(10_000)
        check(!accepting.isAlive && !simulation.isAlive) { "SimLive did not stop" }
    }

    /** The simulation, in real time, until a restart or [close]. Everything here stays on one thread. */
    private fun session() {
        val start = SimPose(30.0, 30.0, Math.PI / 4)
        val colors = "YYRYBYYRYB"
        val spots = listOf(60 to 55, 45 to 85, 30 to 60, 85 to 40, 75 to 85, 100 to 60, 110 to 100, 95 to 110, 60 to 110, 115 to 30)
        val world = SimWorld(SimParams(), start, spots.mapIndexed { i, (x, y) -> SimBall(i + 1, colors[i], x.toDouble(), y.toDouble()) })
        page.gamepads = emptyMap()
        withTeleOpStart(start) {
            SimTeleOp(world, hiveCamera = true, ballCamera = true).use { op ->
                val trace = SimTrace("live", "Drive the simulated robot",
                    "The match TeleOp on a simulated robot. Hold gamepad 2 A to let the auto dog chase balls", "BioBuzzTeleOp", "none", world)
                page.meta = trace.toJson(withSamples = false)
                var stage = ""
                var publishAt = 0.0
                var failure: Throwable? = null
                fun publish() {
                    page.state = SimTrace.json(mapOf(
                        "sample" to SimTrace.Companion.Raw(trace.sample(op.stage, op.shooter.targetRpm, op.aim)),
                        "events" to SimTrace.events(world.events.takeLast(60)),
                        "landings" to SimTrace.landings(world.landings.takeLast(12)),
                        "telemetry" to op.telemetry.all().map { listOf(it.first, it.second) }, "running" to (failure == null)))
                }
                publish()
                synchronized(page) {
                    page.restart?.countDown()
                    page.restart = null
                }
                var wall = System.nanoTime()
                while (page.restart == null && !closed) {
                    val before = world.nanos
                    if (failure == null) try {
                        page.gamepads.let { copy(it, "g1", op.g1); copy(it, "g2", op.g2) }
                        op.loop()
                        if (op.stage != stage) { stage = op.stage; world.event("phase", stage) }
                    } catch (e: Exception) {
                        failure = e
                        world.event("warning", "The OpMode stopped: $e")
                        publish()
                    }
                    if (world.t >= publishAt && failure == null) { publishAt = world.t + 0.03; publish() }
                    wall += (world.nanos - before).coerceAtLeast(15_000_000)
                    val early = wall - System.nanoTime()
                    // Too slow for real time: carry on from here and do not race to catch up.
                    if (early > 0) Thread.sleep(early / 1_000_000, (early % 1_000_000).toInt()) else if (early < -250_000_000) wall = System.nanoTime()
                }
            }
        }
    }

    private fun copy(from: Map<String, Double>, pad: String, to: com.qualcomm.robotcore.hardware.Gamepad) {
        fun axis(key: String) = (from["$pad.$key"] ?: 0.0).coerceIn(-1.0, 1.0).toFloat()
        fun on(key: String) = (from["$pad.$key"] ?: 0.0) > 0.5
        to.left_stick_x = axis("lx"); to.left_stick_y = axis("ly")
        to.right_stick_x = axis("rx"); to.right_stick_y = axis("ry")
        to.left_trigger = axis("lt").coerceAtLeast(0f); to.right_trigger = axis("rt").coerceAtLeast(0f)
        to.a = on("a"); to.b = on("b"); to.x = on("x"); to.y = on("y")
        to.left_bumper = on("lb"); to.right_bumper = on("rb")
        to.left_stick_button = on("ls"); to.right_stick_button = on("rs")
        to.dpad_up = on("up"); to.dpad_down = on("down"); to.dpad_left = on("left"); to.dpad_right = on("right")
    }

    private fun serve() {
        while (!server.isClosed) {
            val client = try { server.accept() } catch (e: IOException) { break }
            thread(isDaemon = true) {
                // The browser went away, or sent something this server cannot read. Neither stops the server.
                try { client.use { answer(it) } } catch (e: IOException) { } catch (e: RuntimeException) { }
            }
        }
    }

    private fun answer(client: Socket) {
        client.soTimeout = 3000
        val input = client.getInputStream().buffered()
        fun badRequest() = client.getOutputStream().write(
            "HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".toByteArray()
        )
        fun line(): String? {
            val text = StringBuilder()
            while (text.length < 8192) {
                when (val c = input.read()) {
                    -1 -> return null
                    '\n'.code -> return text.toString().removeSuffix("\r")
                    else -> text.append(c.toChar())
                }
            }
            return null
        }
        val request = line()?.split(' ') ?: return badRequest()
        var contentLength: Int? = null
        while (true) {
            val header = line() ?: return badRequest()
            if (header.isEmpty()) break
            if (header.startsWith("Content-Length:", ignoreCase = true)) {
                if (contentLength != null) return badRequest()
                contentLength = header.substringAfter(':').trim().toIntOrNull()?.takeIf { it in 0..8192 }
                    ?: return badRequest()
            }
        }
        // A disconnected client can leave a valid-looking control at the start of an incomplete POST.
        val length = contentLength ?: 0
        val payload = input.readNBytes(length)
        if (payload.size != length) return badRequest()
        val body = String(payload, Charsets.US_ASCII)
        val json = "application/json"
        // The page asks again on an error, so it waits for the first simulated robot.
        fun ready(text: String?) = if (text != null) Triple("200 OK", json, text.toByteArray())
            else Triple("503 Service Unavailable", json, "{}".toByteArray())
        val (status, type, bytes) = when (request.take(2).joinToString(" ")) {
            "GET /" -> Triple("200 OK", "text/html; charset=utf-8", html)
            "GET /meta.json" -> ready(page.meta)
            "GET /state.json" -> ready(page.state)
            "POST /gamepad" -> try {
                val controls = mutableMapOf<String, Double>()
                if (body.isNotEmpty()) for (entry in body.split('&')) {
                    if ('=' !in entry) return badRequest()
                    val key = URLDecoder.decode(entry.substringBefore('='), "UTF-8")
                    val value = URLDecoder.decode(entry.substringAfter('='), "UTF-8").toDoubleOrNull()
                    if (key in controls || value == null || !value.isFinite()) return badRequest()
                    controls[key] = value
                }
                page.gamepads = controls
                Triple("200 OK", json, "{}".toByteArray())
            } catch (e: IllegalArgumentException) {
                // Bad percent-encoding. The pads stay as they were.
                Triple("400 Bad Request", "text/plain", "Bad request".toByteArray())
            }
            "POST /reset" -> {
                val done = synchronized(page) { page.restart ?: CountDownLatch(1).also { page.restart = it } }
                val ok = done.await(8, TimeUnit.SECONDS)
                Triple(if (ok) "200 OK" else "503 Service Unavailable", json, "{}".toByteArray())
            }
            else -> Triple("404 Not Found", "text/plain", "Not found".toByteArray())
        }
        client.getOutputStream().run {
            write("HTTP/1.1 $status\r\nContent-Type: $type\r\nContent-Length: ${bytes.size}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n".toByteArray())
            write(bytes)
            flush()
        }
    }
}
