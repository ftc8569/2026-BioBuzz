package org.firstinspires.ftc.teamcode.autodog

import java.io.ByteArrayOutputStream
import java.io.IOException
import java.io.InputStream
import java.lang.reflect.Field
import java.lang.reflect.Modifier
import java.net.ServerSocket
import java.net.Socket
import java.net.URLDecoder
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors

/**
 * The diagnostics web page: what the auto dog sees and decides, served over HTTP so that
 * any browser on the robot's Wi-Fi can watch it, and so that a laptop can pull frames and
 * push detector thresholds (BioBuzzAutoDog: `python -m autodog.robotweb`).
 *
 *   GET  /             the page (one file, nothing loaded from the internet)
 *   GET  /frame.jpg    the newest camera frame as the detector saw it; header X-Frame-N is its number
 *   GET  /state.json   the newest tick, the meta, the FLOWER zones and the detections of that frame
 *   GET  /params.json  every AutoDogVision threshold
 *   POST /set          name=value&name=value (form body or query): sets AutoDogVision thresholds.
 *                      An unknown name or a value that does not parse gives 400 and changes nothing.
 *
 * No FTC and no Android classes, so it runs in a unit test on a laptop. Requests are served
 * on a few daemon threads and never touch the OpMode loop: the providers only read values
 * that the loop has already published.
 */
class AutoDogWeb(
    port: Int,
    private val frame: () -> WebFrame?,
    private val state: () -> String,
    private val params: () -> String = { VisionParams.json() },
    private val set: (Map<String, String>) -> String? = { VisionParams.set(it) },
) : AutoCloseable {
    private val server = ServerSocket(port).apply { reuseAddress = true }
    private val workers: ExecutorService = Executors.newFixedThreadPool(4) { r ->
        Thread(r, "AutoDogWeb-worker").apply { isDaemon = true }
    }
    @Volatile private var running = true
    @Volatile var requests = 0L
        private set
    val port: Int get() = server.localPort

    private val thread = Thread({ accept() }, "AutoDogWeb").apply {
        isDaemon = true
        start()
    }

    private fun accept() {
        while (running) {
            val client = try {
                server.accept()
            } catch (e: IOException) {
                break
            }
            try {
                workers.execute { serve(client) }
            } catch (e: RuntimeException) { // shut down while a browser connects
                close(client)
            }
        }
    }

    private fun close(client: Socket) {
        try {
            client.close()
        } catch (e: IOException) {
        }
    }

    private fun serve(client: Socket) {
        try {
            client.soTimeout = 3000
            val input = client.getInputStream().buffered()
            val requestLine = readLine(input) ?: return
            val parts = requestLine.split(' ')
            if (parts.size < 2) return
            var length: Int? = null
            while (true) {
                val header = readLine(input) ?: return
                if (header.isEmpty()) break
                val colon = header.indexOf(':')
                if (colon <= 0) return
                when (header.substring(0, colon).trim().lowercase()) {
                    "transfer-encoding" -> return
                    "content-length" -> {
                        if (length != null) return
                        length = header.substring(colon + 1).trim().toIntOrNull()?.takeIf { it in 0..MAX_BODY } ?: return
                    }
                }
            }
            if (parts[0] == "POST" && length == null) return
            val body = ByteArray(length ?: 0)
            var got = 0
            while (got < body.size) {
                val n = input.read(body, got, body.size - got)
                if (n < 0) return
                got += n
            }
            requests++
            val target = parts[1]
            val path = target.substringBefore('?')
            val query = if ('?' in target) target.substringAfter('?') else ""
            val reply = respond(parts[0], path, query, String(body, 0, got, Charsets.UTF_8))
            val out = client.getOutputStream()
            val head = StringBuilder("HTTP/1.1 ").append(reply.status).append("\r\nContent-Type: ").append(reply.type)
                .append("\r\nContent-Length: ").append(reply.body.size)
                .append("\r\nCache-Control: no-store\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n")
            for ((k, v) in reply.headers) head.append(k).append(": ").append(v).append("\r\n")
            out.write(head.append("\r\n").toString().toByteArray(Charsets.US_ASCII))
            out.write(reply.body)
            out.flush()
        } catch (e: IOException) {
            // The browser went away.
        } catch (e: RuntimeException) {
            // A provider failed: this request gets no answer, the server stays up.
        } finally {
            close(client)
        }
    }

    private class Reply(val status: String, val type: String, val body: ByteArray, val headers: Map<String, String> = emptyMap())

    private fun text(status: String, body: String, type: String = "application/json") =
        Reply(status, type, body.toByteArray(Charsets.UTF_8))

    private fun respond(method: String, path: String, query: String, body: String): Reply = when {
        method == "GET" && (path == "/" || path == "/index.html") ->
            text("200 OK", AutoDogWebPage.HTML, "text/html; charset=utf-8")
        method == "GET" && path == "/frame.jpg" -> {
            val f = frame()
            if (f == null) text("503 Service Unavailable", "{\"error\":\"no camera frame yet\"}")
            else Reply("200 OK", "image/jpeg", f.jpeg, mapOf("X-Frame-N" to f.seq.toString()))
        }
        method == "GET" && path == "/state.json" -> text("200 OK", state())
        method == "GET" && path == "/params.json" -> text("200 OK", params())
        (method == "POST" || method == "GET") && path == "/set" -> {
            val values = LinkedHashMap<String, String>()
            for (pair in (query + "&" + body).split('&')) {
                if (pair.isBlank()) continue
                val name = URLDecoder.decode(pair.substringBefore('='), "UTF-8").trim()
                values[name] = URLDecoder.decode(pair.substringAfter('=', ""), "UTF-8").trim()
            }
            val error = if (values.isEmpty()) "nothing to set" else set(values)
            if (error != null) text("400 Bad Request", "{\"error\":\"${VisionParams.escape(error)}\"}")
            else text("200 OK", params())
        }
        else -> text("404 Not Found", "{\"error\":\"no such page\"}")
    }

    override fun close() {
        running = false
        try {
            server.close()
        } catch (e: IOException) {
        }
        workers.shutdownNow()
        thread.interrupt()
    }

    companion object {
        const val DEFAULT_PORT = 8570
        private const val MAX_BODY = 1 shl 16

        private fun readLine(input: InputStream): String? {
            val line = ByteArrayOutputStream(128)
            while (true) {
                val c = input.read()
                if (c < 0) return if (line.size() == 0) null else line.toString("UTF-8")
                if (c == '\n'.code) return line.toString("UTF-8").trimEnd('\r')
                if (line.size() >= 8192) return null
                line.write(c)
            }
        }
    }
}

/** One camera frame for the page: its number, and the JPEG of the image the detector ran on. */
class WebFrame(val seq: Long, val jpeg: ByteArray)

/**
 * The detector thresholds (the `@JvmField` vars of [AutoDogVision]) by name, for the web
 * page and the laptop. Only these can be set from the web: nothing here moves the robot.
 */
object VisionParams {
    /** Values outside these crash the detector or make it useless; everything else only has to be at least 0. */
    private val limits = mapOf("shrink" to (1.0 to 8.0), "openPx" to (0.0 to 31.0))

    private fun fields(): List<Field> = AutoDogVision::class.java.declaredFields.filter {
        Modifier.isStatic(it.modifiers) && !Modifier.isFinal(it.modifiers) && !it.isSynthetic &&
            (it.type == Int::class.javaPrimitiveType || it.type == Double::class.javaPrimitiveType ||
                it.type == Boolean::class.javaPrimitiveType || it.type == String::class.java)
    }

    fun names(): List<String> = fields().map { it.name }

    fun escape(s: String) = s.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ")

    fun json(): String = fields().joinToString(",", "{", "}") { f ->
        val v = f.get(null)
        "\"${f.name}\":" + if (v is String) "\"${escape(v)}\"" else v.toString()
    }

    /** Sets every named threshold, or none of them. Returns what is wrong, or null. */
    @Synchronized
    fun set(values: Map<String, String>): String? {
        val byName = fields().associateBy { it.name }
        val parsed = ArrayList<Pair<Field, Any>>()
        for ((name, text) in values) {
            val f = byName[name] ?: return "no threshold named $name"
            val value: Any = when (f.type) {
                Int::class.javaPrimitiveType -> text.toIntOrNull()
                Double::class.javaPrimitiveType -> text.toDoubleOrNull()?.takeIf { !it.isNaN() && !it.isInfinite() }
                Boolean::class.javaPrimitiveType -> when (text) {
                    "true" -> true
                    "false" -> false
                    else -> null
                }
                else -> text
            } ?: return "$name: '$text' is not a ${f.type.simpleName}"
            if (value is Number) {
                val (lo, hi) = limits[name] ?: (0.0 to Double.MAX_VALUE)
                if (value.toDouble() < lo || value.toDouble() > hi) return "$name: $text is outside $lo to $hi"
            }
            parsed.add(f to value)
        }
        for ((f, value) in parsed) f.set(null, value)
        return null
    }
}

/** The JSON of /state.json. */
object WebJson {
    /** The detections of the frame that /frame.jpg serves, so that the page circles the right picture. */
    fun dets(frame: FrameBalls): String = frame.detections.withIndex().joinToString(",", "[", "]") { (i, d) ->
        val r = frame.blobs.getOrNull(i)?.radius ?: d.radius
        "[${StreamJson.num(d.u, 1)},${StreamJson.num(d.v, 1)},${StreamJson.str(d.color)},${StreamJson.num(r, 1)}]"
    }

    fun state(
        meta: String,
        tick: String?,
        frameSeq: Long,
        frameDets: String,
        fieldSize: Double,
        flowers: List<DoubleArray>,
        camera: String,
        phase: String,
    ): String {
        val zones = flowers.joinToString(",", "[", "]") { z -> z.joinToString(",", "[", "]") { StreamJson.num(it) } }
        return "{\"meta\":$meta,\"tick\":${tick ?: "null"},\"frame\":{\"n\":$frameSeq,\"dets\":$frameDets}," +
            "\"field\":${StreamJson.num(fieldSize)},\"flowers\":$zones," +
            "\"camera\":\"${VisionParams.escape(camera)}\",\"phase\":\"${VisionParams.escape(phase)}\"," +
            "\"params\":${VisionParams.json()}}"
    }
}
