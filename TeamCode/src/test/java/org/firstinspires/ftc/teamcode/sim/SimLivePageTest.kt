package org.firstinspires.ftc.teamcode.sim

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.net.ConnectException
import java.net.HttpURLConnection
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.Proxy
import java.net.Socket
import java.net.URL
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

private fun <T : Any> waitFor(what: String, limit: Long = 9_000L, poll: () -> T?): T {
    val until = System.nanoTime() + limit * 1_000_000
    while (true) {
        poll()?.let { return it }
        if (System.nanoTime() > until) fail("Gave up waiting for: $what")
        Thread.sleep(20)
    }
}

/**
 * Starts the live drive page's server on a free loopback port and talks to it as a browser does.
 * The simulation runs in real time, so every wait is for a condition, with a limit that a busy
 * computer does not reach. Each test takes a few seconds.
 */
class SimLivePageTest {
    private companion object {
        /** Where SimLiveServer sets the robot down, and which way it faces. */
        const val START_X = 30.0
        const val START_Y = 30.0
        const val START_H = Math.PI / 4
    }

    private class Answer(val code: Int, val body: String)

    private class Page(val server: SimLiveServer) {
        private fun url(path: String) = URL("http://127.0.0.1:${server.port}$path")

        fun request(path: String, post: String? = null, readSeconds: Int = 12): Answer {
            val c = url(path).openConnection(Proxy.NO_PROXY) as HttpURLConnection
            c.connectTimeout = 5000
            c.readTimeout = readSeconds * 1000
            try {
                if (post != null) {
                    c.requestMethod = "POST"
                    c.doOutput = true
                    c.outputStream.use { it.write(post.toByteArray()) }
                }
                val stream = if (c.responseCode < 400) c.inputStream else c.errorStream
                return Answer(c.responseCode, stream?.use { String(it.readAllBytes()) } ?: "")
            } finally {
                c.disconnect()
            }
        }

        /** Waits for the first simulated robot: until then the page answers 503, as it does to a browser. */
        fun ready(path: String): Answer = waitFor("$path is served") {
            check(server.failure == null) { "The simulation stopped: ${server.failure}" }
            request(path).takeIf { it.code == 200 }
        }

        fun sample(): Map<*, *> = (Json.parse(ready("/state.json").body) as Map<*, *>)["sample"] as Map<*, *>
        fun pad(vararg keys: Pair<String, Double>) = request("/gamepad", keys.joinToString("&") { "g1.${it.first}=${it.second}" })
        fun release() = pad("lx" to 0.0, "ly" to 0.0, "rx" to 0.0)
    }

    private fun serving(block: (Page) -> Unit) = SimLiveServer(0).use { block(Page(it)) }

    private val Map<*, *>.x get() = (this["x"] as Double)
    private val Map<*, *>.y get() = (this["y"] as Double)
    private val Map<*, *>.h get() = (this["h"] as Double)
    private val Map<*, *>.t get() = (this["t"] as Double)

    /** Lets the robot settle, in simulated seconds, whatever the speed of this computer. */
    private fun Page.atRest(): Map<*, *> {
        var before = sample()
        return waitFor("the robot at rest") {
            val now = sample()
            val rested = now.t >= before.t + 0.6
            val still = hypot(now.x - before.x, now.y - before.y) < 0.3
            if (rested && still) now else { if (rested) before = now; null }
        }
    }

    @Test(timeout = 20_000) fun `serves the page and the JSON it reads`() = serving { page ->
        val home = page.request("/")
        assertEquals(200, home.code)
        assertTrue(home.body.contains("/state.json") && home.body.contains("/meta.json") && home.body.contains("/gamepad"))

        val meta = Json.parse(page.ready("/meta.json").body) as Map<*, *>
        listOf("title", "description", "opMode", "alliance").forEach { assertTrue("meta.$it is text", meta[it] is String) }
        assertEquals(SimWorld.FIELD, ((meta["field"] as Map<*, *>)["size"] as Double), 1e-9)
        assertTrue(meta["plan"] is List<*>)
        assertEquals(10, (meta["balls"] as List<*>).size)
        assertTrue("meta.json carries no samples", (meta["samples"] as List<*>).isEmpty())

        val state = Json.parse(page.ready("/state.json").body) as Map<*, *>
        assertEquals(true, state["running"])
        assertTrue(state["events"] is List<*>)
        assertEquals("nothing was shot yet", emptyList<Any>(), state["landings"])
        assertTrue("telemetry is rows of [label, value]", (state["telemetry"] as List<*>).all { it is List<*> && it.size == 2 })
        val s = state["sample"] as Map<*, *>
        listOf("t", "x", "y", "h", "px", "py", "ph", "rpm", "target", "blocker", "intake", "volts").forEach {
            assertTrue("sample.$it is a number", s[it] is Double)
        }
        assertEquals(4, (s["w"] as List<*>).size)
        assertTrue(s["stage"] is String)
        assertEquals(10, (s["b"] as List<*>).size)
        assertEquals(START_X, s.x, 0.5)
        assertEquals(START_Y, s.y, 0.5)
        assertNull(page.server.failure)
    }

    @Test fun `the live and the replay page draw with the same code`() {
        fun shared(name: String) = SimLivePageTest::class.java.getResource("/sim/$name")!!.readText().let { page ->
            Regex("(?:/\\*|//) ---- shared with the other page.*?---- end shared ----", RegexOption.DOT_MATCHES_ALL).findAll(page).map { it.value }.toList()
        }
        val live = shared("live.html")
        assertEquals(2, live.size)
        assertEquals(shared("replay.html"), live)
    }

    @Test(timeout = 20_000) fun `a stick moves the robot the right way and letting go stops it`() = serving { page ->
        val start = page.sample()
        assertEquals(200, page.pad("ly" to -1.0).code)
        // Forward is the way the robot faces.
        val ahead = waitFor("the robot to drive forward") {
            page.sample().takeIf { (it.x - START_X) * cos(START_H) + (it.y - START_Y) * sin(START_H) > 8 }
        }
        assertTrue("moved in front of it, not sideways", Math.abs(-(ahead.x - START_X) * sin(START_H) + (ahead.y - START_Y) * cos(START_H)) < 3)
        assertEquals("a sample is newer than the one before", true, ahead.t > start.t)
        assertTrue("the wheels are driven", (ahead["w"] as List<*>).any { Math.abs(it as Double) > 0.1 })

        assertEquals(200, page.release().code)
        val stopped = page.atRest()
        assertTrue("the wheels are off", (stopped["w"] as List<*>).all { Math.abs(it as Double) < 1e-6 })
        val later = waitFor("another simulated second") { page.sample().takeIf { it.t >= stopped.t + 1.0 } }
        assertTrue("it stays where it stopped", hypot(later.x - stopped.x, later.y - stopped.y) < 0.3)

        // Strafing right is toward the robot's right-hand side.
        page.pad("lx" to 1.0)
        val right = waitFor("the robot to strafe right") {
            page.sample().takeIf { hypot(it.x - stopped.x, it.y - stopped.y) > 8 }
        }
        val dx = right.x - stopped.x
        val dy = right.y - stopped.y
        assertTrue("toward the right of its heading", dx * sin(START_H) - dy * cos(START_H) > 6)
        page.release()
        page.atRest()

        page.pad("rx" to 1.0)
        val turned = waitFor("the robot to turn clockwise") { page.sample().takeIf { it.h < START_H - 0.5 } }
        assertTrue(turned.h < START_H)
        page.release()
    }

    @Test(timeout = 20_000) fun `reset puts the robot back where it started`() = serving { page ->
        page.pad("ly" to -1.0)
        val moved = waitFor("the robot to leave the start") { page.sample().takeIf { hypot(it.x - START_X, it.y - START_Y) > 10 } }
        page.release()
        assertEquals(200, page.request("/reset", "", readSeconds = 15).code)
        val back = page.sample()
        assertTrue("the clock starts again", back.t < moved.t)
        assertEquals(START_X, back.x, 0.5)
        assertEquals(START_Y, back.y, 0.5)
        assertEquals(START_H, back.h, 0.05)
        // The sticks were let go of before the restart, so it stays there.
        val later = waitFor("another simulated second") { page.sample().takeIf { it.t >= back.t + 1.0 } }
        assertTrue(hypot(later.x - START_X, later.y - START_Y) < 0.5)
        assertNull(page.server.failure)
    }

    @Test(timeout = 20_000) fun `an unknown path is not found`() = serving { page ->
        assertEquals(404, page.request("/nothing.json").code)
        assertEquals(404, page.request("/gamepad").code)
        assertEquals(404, page.request("/state.json", "").code)
        assertEquals(200, page.request("/").code)
    }

    private fun raw(port: Int, bytes: ByteArray) {
        Socket().use { s ->
            s.connect(InetSocketAddress(InetAddress.getLoopbackAddress(), port), 5000)
            s.soTimeout = 8000
            s.getOutputStream().apply { write(bytes); flush() }
            // Nothing more is coming, so the server sees the end of the request at once.
            s.shutdownOutput()
            // The answer, if there is one, is not what is tested; the server must be alive afterwards.
            runCatching { s.getInputStream().readNBytes(64) }
        }
    }

    @Test(timeout = 20_000) fun `a truncated post cannot press a gamepad control`() = serving { page ->
        val before = page.sample()
        raw(page.server.port, "POST /gamepad HTTP/1.1\r\nContent-Length: 100\r\n\r\ng1.ly=-1".toByteArray())
        val after = waitFor("another half second") { page.sample().takeIf { it.t >= before.t + 0.5 } }
        assertTrue(hypot(after.x - before.x, after.y - before.y) < 0.5)
    }

    @Test(timeout = 20_000) fun `malformed gamepad input does not stop the server`() = serving { page ->
        val before = page.sample()
        val bad = listOf(
            "g1.ly=%ZZ&g1.lx=%&=%E0%A4%A", "g1.ly=NaN&g1.lx=Infinity&g1.rx=-1e999&g1.rt=abc", "&&&===&&=", "g1.lx=" + "9".repeat(5000),
            "g1.ly=-1&g1.ly=1&junk", "",
        )
        bad.forEach { body -> page.request("/gamepad", body).also { assertTrue("${it.code}", it.code in listOf(200, 400)) } }
        listOf(
            "POST /gamepad HTTP/1.1\r\nContent-Length: 100\r\n\r\ng1.ly=-1",
            "POST /gamepad HTTP/1.1\r\nContent-Length: abc\r\n\r\nx=1",
            "POST /gamepad HTTP/1.1\r\nContent-Length: -5\r\n\r\n",
            "POST /gamepad HTTP/1.1\r\nContent-Length: 99999999999999999999\r\n\r\n",
            "\u0000\u0001\u00ff garbage\r\n\r\n", "POST", "\r\n\r\n", "GET\r\n\r\n", "POST /gamepad HTTP/1.1\r\n" + "X: y\r\n".repeat(3000),
        ).forEach { raw(page.server.port, it.toByteArray(Charsets.ISO_8859_1)) }
        raw(page.server.port, ByteArray(0))

        assertEquals(200, page.request("/state.json").code)
        val after = waitFor("another simulated second") { page.sample().takeIf { it.t >= before.t + 1.0 } }
        assertTrue("junk never drove the robot", hypot(after.x - before.x, after.y - before.y) < 0.5)
        // The pads still work.
        page.pad("ly" to -1.0)
        waitFor("the robot to drive") { page.sample().takeIf { hypot(it.x - before.x, it.y - before.y) > 5 } }
        page.release()
        assertNull(page.server.failure)
    }

    @Test(timeout = 20_000) fun `closing stops the server and its simulation`() {
        val server = SimLiveServer(0)
        val port = server.port
        assertTrue(port in 1..65535)
        assertFalse(server.isClosed)
        assertEquals(200, Page(server).request("/").code)
        server.close()
        assertTrue(server.isClosed)
        try {
            Socket().use { it.connect(InetSocketAddress(InetAddress.getLoopbackAddress(), port), 3000) }
            fail("the port still accepts connections")
        } catch (expected: ConnectException) {
        }
        // Closing twice is harmless, and the port can be used again.
        server.close()
        java.net.ServerSocket(port, 1, InetAddress.getLoopbackAddress()).close()
    }

    @Test(timeout = 20_000) fun `listens on the loopback address only`() = serving { page ->
        val other = java.net.NetworkInterface.getNetworkInterfaces().toList().flatMap { it.inetAddresses.toList() }
            .firstOrNull { !it.isLoopbackAddress && it is java.net.Inet4Address }
        if (other != null) {
            try {
                Socket().use { it.connect(InetSocketAddress(other, page.server.port), 2000) }
                fail("reachable at $other")
            } catch (expected: java.io.IOException) {
            }
        }
    }
}

/** Just enough JSON to read what the page reads: objects, arrays, strings, numbers, true, false, null. */
private object Json {
    fun parse(text: String): Any? = Reader(text).run { value().also { skip(); check(i == text.length) { "text after the JSON at $i" } } }

    private class Reader(val s: String) {
        var i = 0
        fun skip() { while (i < s.length && s[i].isWhitespace()) i++ }
        fun eat(c: Char) { skip(); check(i < s.length && s[i] == c) { "expected '$c' at $i" }; i++ }
        fun value(): Any? {
            skip()
            return when (val c = s[i]) {
                '{' -> { i++; val m = linkedMapOf<String, Any?>(); skip()
                    if (s[i] == '}') i++ else do { skip(); val k = string(); eat(':'); m[k] = value(); skip() } while (s[i++] == ',')
                    m }
                '[' -> { i++; val l = mutableListOf<Any?>(); skip()
                    if (s[i] == ']') i++ else do { l += value(); skip() } while (s[i++] == ',')
                    l }
                '"' -> string()
                't' -> literal("true", true)
                'f' -> literal("false", false)
                'n' -> literal("null", null)
                else -> { check(c == '-' || c.isDigit()) { "unexpected '$c' at $i" }
                    val from = i; while (i < s.length && (s[i].isDigit() || s[i] in "+-.eE")) i++; s.substring(from, i).toDouble() }
            }
        }
        fun literal(word: String, v: Any?): Any? { check(s.startsWith(word, i)) { "bad literal at $i" }; i += word.length; return v }
        fun string(): String {
            check(s[i] == '"') { "expected a string at $i" }
            i++
            val out = StringBuilder()
            while (s[i] != '"') {
                if (s[i] == '\\') {
                    i++
                    when (val e = s[i]) {
                        'u' -> { out.append(s.substring(i + 1, i + 5).toInt(16).toChar()); i += 4 }
                        'n' -> out.append('\n'); 't' -> out.append('\t'); 'r' -> out.append('\r')
                        else -> out.append(e)
                    }
                } else out.append(s[i])
                i++
            }
            i++
            return out.toString()
        }
    }
}
