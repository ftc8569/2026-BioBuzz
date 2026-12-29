package org.firstinspires.ftc.teamcode.hardware

import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.DigitalChannel
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import org.firstinspires.ftc.teamcode.diagnostics.LoopProfiler

/** Resolve SDK ports once in INIT. BulkData returns raw ticks, independent of motor reversal. */
internal class BulkPorts(hubs: List<LynxModule>) {
    private val connections = hubs.map { it.connectionInfo }

    private fun hub(connection: String): Int {
        val index = connections.indexOf(connection)
        require(index >= 0) { "Cannot resolve Lynx module for $connection" }
        return index
    }

    fun motor(motor: DcMotor) = Port(
        hub(motor.controller.connectionInfo), motor.portNumber,
        if (motor.direction == DcMotorSimple.Direction.REVERSE) -1 else 1
    )

    // DigitalChannel has no public channel accessor. SDK 12 appends this to the controller ID.
    fun beam(input: DigitalChannel): Port {
        val info = input.connectionInfo
        val number = info.substringAfterLast("; digital port", "").trim().toIntOrNull()
        require(number != null && number in 0..7) { "Cannot resolve digital port for $info" }
        return Port(hub(info.substringBeforeLast("; digital port")), number)
    }

    class Port(val hub: Int, val number: Int, val sign: Int = 1)
}

internal class HubFrame(
    val started: Long,
    private val packets: Array<LynxModule.BulkData>
) {
    fun blocked(port: BulkPorts.Port) = !packets[port.hub].getDigitalChannelState(port.number)
    fun ticks(port: BulkPorts.Port) = packets[port.hub].getMotorCurrentPosition(port.number)
    fun position(port: BulkPorts.Port) = ticks(port) * port.sign
    fun velocity(port: BulkPorts.Port) = packets[port.hub].getMotorVelocity(port.number).toDouble()
}

/** Only this reader polls bulk packets and Pinpoint after START. No worker writes actuators. */
internal class AsyncSdkReads(
    private val hubs: List<LynxModule>,
    private val localizer: Localizer,
    private val driver: GoBildaPinpointDriver,
    private val profiler: LoopProfiler,
    private val visionMillis: () -> Double
) : AutoCloseable {
    class PoseSample(val started: Long, val millis: Double, val state: MotionState)
    class ReadFailure(message: String) : IllegalStateException(message)

    @Volatile private var frame: HubFrame? = null
    @Volatile private var pose: PoseSample? = null
    @Volatile private var failure: String? = null
    @Volatile private var stopping = false
    @Volatile private var polls = 0L
    @Volatile private var fixes = 0L
    @Volatile private var rejected = 0L
    private var nextPose = 0L
    private var poseAttempted = false
    private var frames = 0L
    private var unavailable = 0L
    private val worker = Thread(::run, "BioBuzz SDK inputs").apply { isDaemon = true }

    fun start() {
        require(hubs.isNotEmpty()) { "No Lynx hubs for SDK inputs" }
        // Prime once before scheduling any command. Never authorize outputs against a blank frame.
        readHubs()
        worker.start()
    }

    private fun readHubs() {
        val started = profiler.nanoTime()
        val packets = Array(hubs.size) { i ->
            if (stopping) throw InterruptedException("SDK reads stopped")
            val packet = hubs[i].bulkData
            if (packet.isFake) throw ReadFailure("Bulk read failed on hub ${hubs[i].moduleAddress}")
            packet
        }
        if (!stopping) {
            frame = HubFrame(started, packets)
            polls++
        }
    }

    internal fun poll() {
        readHubs()
        if (stopping) return
        val started = profiler.nanoTime()
        if (poseAttempted && started - nextPose < 0) return
        poseAttempted = true
        val sample = try {
            localizer.update()
            val millis = visionMillis()
            if (driver.deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY) {
                val state = localizer.state()
                val p = state.pose()
                val v = state.velocity()
                if (p.x().isFinite() && p.y().isFinite() && p.heading().isFinite() &&
                    v.vx.isFinite() && v.vy.isFinite() && v.omega.isFinite()
                ) PoseSample(started, millis, state) else null
            } else null
        } catch (_: RuntimeException) {
            null
        }
        if (stopping) return
        val now = profiler.nanoTime()
        pose = sample?.takeIf { now - started in 0L..MAX_AGE }
        if (pose == null) {
            rejected++
            nextPose = now + 100_000_000L
        } else {
            fixes++
            nextPose = started + 15_000_000L
        }
    }

    private fun run() {
        try {
            while (!stopping) {
                poll()
                Thread.sleep(1)
            }
        } catch (e: Exception) {
            if (!stopping) failure = e.message ?: e.javaClass.simpleName
        }
    }

    fun beginFrame(): HubFrame {
        frames++
        failure?.let { throw ReadFailure(it) }
        val current = frame ?: throw ReadFailure("No SDK bulk snapshot")
        if (profiler.nanoTime() - current.started !in 0L..MAX_AGE) throw ReadFailure("SDK bulk snapshot expired")
        return current
    }

    fun fresh(): PoseSample? {
        val current = pose?.takeIf { profiler.nanoTime() - it.started in 0L..MAX_AGE }
        if (current == null) unavailable++
        return current
    }

    fun summary() = "frames=$frames bulk=$polls poses=$fixes rejected=$rejected unavailable=$unavailable"

    fun requestStop() { stopping = true }

    override fun close() {
        requestStop()
        if (!worker.isAlive) return
        val interrupted = Thread.interrupted()
        try {
            worker.join(500)
            check(!worker.isAlive) { "SDK inputs worker did not stop" }
        } finally {
            if (interrupted) Thread.currentThread().interrupt()
        }
    }

    private companion object {
        const val MAX_AGE = 50_000_000L
    }
}
