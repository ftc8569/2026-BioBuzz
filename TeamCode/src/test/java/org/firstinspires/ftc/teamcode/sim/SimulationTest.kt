package org.firstinspires.ftc.teamcode.sim

import org.firstinspires.ftc.teamcode.autos.BluePreloadParkClose
import org.firstinspires.ftc.teamcode.autos.BluePreloadParkFar
import org.firstinspires.ftc.teamcode.autos.GuardedAuto
import org.firstinspires.ftc.teamcode.autos.BlueAutoDogTest
import org.firstinspires.ftc.teamcode.autos.MoveForwardLeft
import org.firstinspires.ftc.teamcode.autos.RedAutoDogTest
import org.firstinspires.ftc.teamcode.autos.RedPreloadParkClose
import org.firstinspires.ftc.teamcode.autos.RedPreloadParkFar
import org.firstinspires.ftc.teamcode.autos.old.BackupAutoBlueLeft
import org.firstinspires.ftc.teamcode.autos.old.BackupAutoBlueRight
import org.firstinspires.ftc.teamcode.autos.old.BackupAutoRedLeft
import org.firstinspires.ftc.teamcode.autos.old.BackupAutoRedRight
import org.firstinspires.ftc.teamcode.autos.old.BasicBlueAuto
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzAuto
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzAutoBlue
import org.firstinspires.ftc.teamcode.autos.old.BioBuzzRed1_5
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.subsystems.ShooterLqrTuning
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.firstinspires.ftc.teamcode.autos.CenteredAutoShots
import org.junit.ClassRule
import org.junit.BeforeClass
import org.junit.Test
import java.io.File
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot

/**
 * Drives the team's real OpModes on a simulated robot and checks what the robot did. Every run is
 * also written to TeamCode/build/sim/replay.html. See docs/simulation.md for what is modelled.
 */
class SimulationTest {
    companion object {
        @ClassRule @JvmField val centeredTurret = CenteredAutoShots()
        private val traces = mutableListOf<SimTrace>()

        @BeforeClass @JvmStatic fun loadOpenCv() = nu.pattern.OpenCV.loadLocally()

        @AfterClass @JvmStatic fun writeReplay() {
            val page = checkNotNull(SimulationTest::class.java.getResource("/sim/replay.html")).readText()
            val marker = "/*__RUNS__*/[]"
            check(page.split(marker).size == 2) { "replay.html must contain $marker once" }
            val runs = traces.sortedBy { it.title }.joinToString(",\n", "[", "]") { it.toJson() }
            // The stress summary (tools/sim/stress.sh) is optional: without it the page has no "How sure" section.
            val stressMarker = "/*__STRESS__*/{}"
            check(page.split(stressMarker).size == 2) { "replay.html must contain $stressMarker once" }
            val stress = SimulationTest::class.java.getResource("/sim/stress.json")?.readText()?.trim().orEmpty().ifEmpty { "{}" }
            File("build/sim").mkdirs()
            File("build/sim/replay.html").writeText(page.replace(marker, runs).replace(stressMarker, stress.replace("</", "<\\/")))
        }
    }

    private fun finish(trace: SimTrace) {
        traces += trace
        assertEquals(emptyList<String>(), trace.failures)
    }

    // ---- Autonomous

    private fun auto(
        type: Class<out GuardedAuto>, title: String, description: String, alliance: String,
        shots: Int, park: SimPose?, balls: List<SimBall> = emptyList(),
        params: SimParams = SimParams(), placement: SimPose = SimPose(0.0, 0.0, 0.0), cameraPitchErrorDeg: Double = 0.0,
        id: String = type.simpleName, eachLoop: (SimAuto) -> Unit = {}, parkInches: Double = 1.0, parkDegrees: Double = 4.0, wallSpeed: Double = 5.0,
        obstacleContacts: Int = 0, inHive: Int = 0, leftWall: Boolean = true, extra: (SimAuto) -> Unit = {},
    ) {
        val run = SimAuto(type, params, balls, placement, cameraPitchErrorDeg, eachLoop = eachLoop).run(title, description, alliance, id)
        val t = run.trace
        val w = run.world
        t.check("No error from the OpMode", run.error == null, run.error ?: "none")
        t.check("Finished in 30 s", run.finishedAt != null, run.finishedAt?.let { "%.1f s".format(it) } ?: "still running")
        // [park] is written out here, so a path that is moved by accident fails too.
        park?.let {
            val off = hypot(w.pose.x - it.x, w.pose.y - it.y)
            t.check("Stops within %.0f in of the parking spot".format(parkInches), off <= parkInches, "%.1f in away".format(off))
            t.check("Faces within %.0f deg of the parked heading".format(parkDegrees), w.headingErrorTo(it.h) <= parkDegrees,
                "%.1f deg off".format(w.headingErrorTo(it.h)))
        }
        SimAlliance.values().firstOrNull { it.text == alliance }?.takeIf { park != null }?.let {
            t.check("Parked in the LOADING ZONE", w.inLoadingZone(it), if (w.inLoadingZone(it)) "in it" else "outside it")
            // A route that ends with the robot's side on the wall is a finding: it stays pinned here, not hidden.
            t.check(if (leftWall) "No longer touching the wall" else "Still touching the wall at the end (known)", w.left == leftWall,
                "%.2f in from the wall".format(w.wallGap))
        }
        t.check("At rest at the end", w.stopped, "%.1f in/s".format(hypot(w.vx, w.vy)))
        t.check("Fired $shots balls", w.shots == shots, "${w.shots}")
        t.check("Never ran into a wall faster than %.0f in/s".format(wallSpeed), w.hardestWallHit <= wallSpeed,
            "%.0f in/s".format(w.hardestWallHit))
        t.check("Touched the HIVE frame or a FLOWER at most $obstacleContacts times", w.obstacleContacts <= obstacleContacts,
            "%d times, hardest %.0f in/s".format(w.obstacleContacts, w.hardestObstacleHit))
        t.check("At least $inHive shots in a HIVE", w.shotsIn >= inHive, "${w.shotsIn} in, ${w.shots - w.shotsIn} missed, ${w.tips} tips")
        t.check("Every motor is off after stop", run.motorsOff, if (run.motorsOff) "off" else "power left on")
        extra(run)
        finish(t)
    }

    private val preload = SimParams().preload

    private fun redPark(x: Double, y: Double, degrees: Double) = SimPose(x, y, Math.toRadians(degrees))
    /** The same spot for the other alliance: the FIELD turned by 180 degrees. */
    private val SimPose.blue get() = SimPose(SimWorld.FIELD - x, SimWorld.FIELD - y, h + Math.PI)
    private val close = redPark(11.33, 94.18, 90.0)
    private val far = redPark(12.37, 117.24, -90.0)
    private val collected = redPark(14.5, 108.0, 4.4)
    private val backup = redPark(12.66, 106.0, 180.0)
    private val preloadText = "Shoots the preload standing still, then follows the curve to its parking spot."

    // The close routines start with the robot against the wall and scrape a corner on it as they turn away.
    @Test fun `red preload park close`() = auto(RedPreloadParkClose::class.java, "Red preload, park close", preloadText, "red", preload, close, wallSpeed = 8.0,
        obstacleContacts = 1, inHive = 3) // Grazes the HIVE frame's bar end at (36, 53), 0 in/s: the path is within the robot's reach of it.
    @Test fun `red preload park far`() = auto(RedPreloadParkFar::class.java, "Red preload, park far", preloadText, "red", preload, far, inHive = 3)
    @Test fun `blue preload park close`() = auto(BluePreloadParkClose::class.java, "Blue preload, park close", preloadText, "blue", preload, close.blue, wallSpeed = 8.0,
        obstacleContacts = 1, inHive = 3)
    @Test fun `blue preload park far`() = auto(BluePreloadParkFar::class.java, "Blue preload, park far", preloadText, "blue", preload, far.blue, inHive = 3)

    // Known limits of the older routes, which were drawn without the robot's outline: an 18 in robot meets
    // the wall on the way in. They are recorded here so that they do not get worse. See docs/simulation.md.
    @Test fun `older basic red`() = auto(BioBuzzAuto::class.java, "Old: basic red", "Shoots, then drives straight to the parking spot.", "red", preload, redPark(8.97, 97.89, 270.0),
        wallSpeed = 20.0, obstacleContacts = 1, leftWall = false, inHive = 0) // Measured: 50 in/s into the HIVE frame at (38, 42); all 4 shots go out of the rear into the wall (GUESS shooterYawDeg).
    @Test fun `older basic blue`() = auto(BasicBlueAuto::class.java, "Old: basic blue", "Shoots, then drives straight to the parking spot.", "blue", preload, SimPose(132.96, 41.50, Math.PI / 2),
        wallSpeed = 20.0, obstacleContacts = 1, leftWall = false, inHive = 3) // Measured: 52 in/s into the HIVE frame at (102, 99).

    private val collectText = "Shoots, collects two balls, returns to shoot at the same HIVE and parks outside the frame."
    /** At the end of path 1, in the corner. */
    private fun wallBalls(blue: Boolean) = listOf(9.0 to 9.0, 5.0 to 7.0).mapIndexed { i, (x, y) ->
        SimBall(i + 1, 'Y', if (blue) SimWorld.FIELD - x else x, if (blue) SimWorld.FIELD - y else y) }

    private fun checkCollection(run: SimAuto) {
        val reason = run.telemetry["Auto shot"]
        run.trace.check("Picked up both balls", run.world.pickups == 2, "${run.world.pickups}")
        run.trace.check("Both feeds qualified", reason == null, reason ?: "no timeout")
    }

    @Test fun `older collecting red`() = auto(BioBuzzRed1_5::class.java, "Red shoot, collect, shoot", collectText, "red",
        4, collected, balls = wallBalls(false), wallSpeed = 0.0, inHive = 3, extra = ::checkCollection)
    @Test fun `older collecting blue`() = auto(BioBuzzAutoBlue::class.java, "Blue shoot, collect, shoot", collectText, "blue",
        4, collected.blue, balls = wallBalls(true), wallSpeed = 0.0, inHive = 3, extra = ::checkCollection)

    @Test fun `a stalled backup route times out on the simulated clock`() {
        val run = SimAuto(BackupAutoRedLeft::class.java, SimParams(gripAccel = 0.0))
            .run("Stalled backup", "No traction", "red")
        assertTrue(run.error, run.error?.contains("Pedro path timed out") == true)
        assertEquals(8.0, run.world.t, 0.03)
        assertEquals(null, run.finishedAt)
        assertTrue(run.motorsOff)
    }

    private val backupText = "One straight line to the loading zone, then holds that pose until Stop. No shot."
    @Test fun `backup red left`() = auto(BackupAutoRedLeft::class.java, "Backup: red left", backupText, "red", 0, backup)
    @Test fun `backup red right`() = auto(BackupAutoRedRight::class.java, "Backup: red right", backupText, "red", 0, backup)
    @Test fun `backup blue left`() = auto(BackupAutoBlueLeft::class.java, "Backup: blue left", backupText, "blue", 0, backup.blue)
    @Test fun `backup blue right`() = auto(BackupAutoBlueRight::class.java, "Backup: blue right", backupText, "blue", 0, backup.blue)

    private val chaseText = "Test routine: shoots, chases balls on its own half with the camera, then drives to the close parking spot."
    private fun chaseBalls(blue: Boolean) = listOf(
        Triple(40.0, 30.0, 'Y'), Triple(30.0, 48.0, 'R'), Triple(28.0, 70.0, 'Y'), Triple(95.0, 40.0, 'Y')
    ).mapIndexed { i, (x, y, c) ->
        SimBall(i + 1, c, if (blue) SimWorld.FIELD - x else x, if (blue) SimWorld.FIELD - y else y) }

    private fun chased(run: SimAuto) {
        run.trace.check("Collected 3 balls with the auto dog", run.world.pickups >= 3, "${run.world.pickups}")
        run.trace.check("Left the other alliance's ball alone", run.world.balls.any { it.id == 4 }, "ball 4")
    }
    @Test fun `red auto dog`() = auto(RedAutoDogTest::class.java, "Auto dog: red preload, chase, park", chaseText, "red",
        preload, close, balls = chaseBalls(false), inHive = 3, extra = ::chased)
    @Test fun `blue auto dog`() = auto(BlueAutoDogTest::class.java, "Auto dog: blue preload, chase, park", chaseText, "blue",
        preload, close.blue, balls = chaseBalls(true), inHive = 3, extra = ::chased)

    /**
     * The first ball is between the side frames, 10.8 in from the left bar's inner face (the nearest the own half allows),
     * and the robot reaches it along y. The second is behind the left bar from there and from the start: the dog leaves it,
     * and the way to the parking spot from between the frames goes round the bar's end.
     */
    private val frameBalls = listOf(SimBall(1, 'Y', 58.8, 64.0), SimBall(2, 'Y', 36.0, 80.0))
    private fun framed(run: SimAuto) {
        run.trace.check("Collected the ball between the side frames", run.world.pickups == 1, "${run.world.pickups}")
        run.trace.check("Left the ball behind the bar alone", run.world.balls.any { it.id == 2 }, "ball 2")
        // The robot turns to face the ball inside a corridor 45 in wide, 10.8 in from the bar: its corner swings 12.7 in, the clearance is the 9 in half width plus 1 in.
        run.trace.check("Only grazed the bars, at 3 in/s or less", run.world.hardestObstacleHit <= 3.0, "%.0f in/s".format(run.world.hardestObstacleHit))
    }
    @Test fun `red auto dog with a ball between the side frames and one behind a bar`() = auto(RedAutoDogTest::class.java,
        "Auto dog: ball between the side frames, ball behind a bar", chaseText, "red", preload, close, id = "dog-frame-red", balls = frameBalls,
        obstacleContacts = 4, inHive = 3, extra = ::framed)
    @Test fun `blue auto dog with a ball between the side frames and one behind a bar`() = auto(BlueAutoDogTest::class.java,
        "Auto dog: blue, ball between the side frames, ball behind a bar", chaseText, "blue", preload, close.blue, id = "dog-frame-blue",
        balls = frameBalls.map { SimBall(it.id, it.color, SimWorld.FIELD - it.x, SimWorld.FIELD - it.y) }, obstacleContacts = 4, inHive = 3, extra = ::framed)

    /**
     * With the frame switched off in the selector, the dog drives at a ball that lies against the left bar, as it did before. It
     * gives up when the robot has not moved for 1.5 s, instead of pushing until 30 s, and then parks round the bar.
     */
    @Test fun `auto dog that is blocked by a bar gives up and parks`() {
        AutoDogTuning.avoidFrame = false
        try {
            var contactAt: Double? = null
            var doneAt: Double? = null
            auto(RedAutoDogTest::class.java, "Off: auto dog blocked by a bar", chaseText, "red", preload, close, id = "off-dog-blocked",
                balls = listOf(SimBall(1, 'Y', 45.0, 62.0)), obstacleContacts = 3, inHive = 3, eachLoop = {
                    if (contactAt == null && it.world.obstacleContacts > 0) contactAt = it.world.t
                    if (doneAt == null && it.telemetry["Auto dog"]?.startsWith("done") == true) doneAt = it.world.t
                }) {
                it.trace.check("Ended the chase as blocked", it.telemetry["Auto dog"]?.contains("robot blocked") == true, it.telemetry["Auto dog"] ?: "-")
                val after = doneAt?.let { end -> contactAt?.let { end - it } }
                it.trace.check("Gave up within 3 s of touching the bar", after != null && after < 3.0, "%.2f s".format(after ?: Double.NaN))
            }
        } finally {
            AutoDogTuning.avoidFrame = true
        }
    }

    @Test fun `move forward left`() = auto(MoveForwardLeft::class.java, "Move forward left",
        "Half power on two wheels for a quarter of a second.", "none", 0, park = null, placement = SimPose(60.0, 60.0, 0.0)) {
        val moved = it.world.odometry
        it.trace.check("Moved forward and left", moved.x > 0.5 && moved.y > 0.5, "%.1f in forward, %.1f in left".format(moved.x, moved.y))
    }

    // ---- Autonomous when something is off

    @Test fun `odometry two percent off and a weak wheel`() = auto(RedPreloadParkFar::class.java,
        "Off: odometry 2% short, one wheel 15% weak", preloadText, "red", preload, far, id = "off-odometry",
        params = SimParams(odometryScale = -0.02, wheelStrength = listOf(1.0, 0.85, 1.0, 1.0)), parkInches = 4.0, inHive = 3)

    /** Two degrees over the 117 in to the parking spot is more than the 3 in the robot has to the wall there. */
    @Test fun `robot set down crooked`() = auto(RedPreloadParkFar::class.java,
        "Off: set down 1 in and 2 deg wrong", preloadText, "red", preload, far, id = "off-placement",
        placement = SimPose(-1.0, 1.0, Math.toRadians(2.0)), parkInches = 6.0, parkDegrees = 5.0, wallSpeed = 20.0, inHive = 3)

    @Test fun `tired battery and slow flywheels`() = auto(RedPreloadParkClose::class.java,
        "Off: 11.5 V battery, flywheels 40% slower", preloadText, "red", preload, close, id = "off-battery",
        params = SimParams(batteryOpenVolts = 11.5, shooterTau = 0.84),
        wallSpeed = 6.0, obstacleContacts = 1, inHive = 3) // The wall contact at the start is 5.0x in/s now (it was just under 5 before the shared grip).

    @Test fun `flywheels that spin up ten times faster`() = auto(RedPreloadParkFar::class.java,
        "Off: flywheels spin up in 0.06 s", preloadText, "red", preload, far, id = "off-fast-flywheels",
        params = SimParams(shooterTau = 0.06), inHive = 3)

    @Test fun `flywheels that spin up slowly`() = auto(RedPreloadParkFar::class.java,
        "Off: flywheels spin up in 1.5 s", preloadText, "red", preload, far, id = "off-slow-flywheels",
        params = SimParams(shooterTau = 1.5), inHive = 3)

    private val weakFlywheels = SimParams().let { it.copy(shooterRpmPerVolt = 0.9 * it.shooterRpmPerVolt) }

    /**
     * A known limit, recorded so that it is not forgotten: the controller never gets within the 1% that
     * opens the blocker, so the auto waits 7 s, keeps its balls and parks. See docs/simulation.md.
     */
    @Test fun `flywheels ten percent weaker than the estimate do not shoot`() = auto(RedPreloadParkFar::class.java,
        "Off: flywheels 10% weaker than kV says", "Never reaches the target speed, so it does not shoot. Then it parks.",
        "red", 0, far, id = "off-weak-flywheels", params = weakFlywheels) {
        it.trace.check("Kept its balls", it.world.hopper == preload, "${it.world.hopper}")
    }

    @Test fun `weak flywheels shoot once the measured spin-up is in the controller`() {
        val before = ShooterLqrTuning.kA
        ShooterLqrTuning.kA = weakFlywheels.shooterTau * ShooterLqrTuning.kV
        try {
            auto(RedPreloadParkFar::class.java, "Off: the same weak flywheels, measured kA", preloadText, "red", preload, far,
                id = "off-weak-flywheels-tuned", params = weakFlywheels, inHive = 3)
        } finally {
            ShooterLqrTuning.kA = before
        }
    }

    @Test fun `ball camera tilted three degrees`() = auto(RedAutoDogTest::class.java,
        "Off: ball camera tilted 3 deg", chaseText, "red", preload, close, id = "off-camera", balls = chaseBalls(false),
        cameraPitchErrorDeg = 3.0, inHive = 3, extra = ::chased)

    /**
     * Found by the HIVE frame: with the camera gone the dog's straight line to the parking spot ended against the bar
     * end of the frame at (46, 51) and the follower pushed there until 30 s. It now drives round the bar and parks.
     */
    @Test fun `ball camera unplugged in the chase`() {
        var pulledAt: Double? = null
        var gaveUpAt: Double? = null
        auto(RedAutoDogTest::class.java, "Off: ball camera stops during the chase", chaseText, "red", preload, close,
            id = "off-unplugged", balls = chaseBalls(false), inHive = 3, eachLoop = {
                val t = it.world.t
                val pulled = pulledAt
                if (pulled == null) { if (it.aim != null) { pulledAt = t; it.ballCamera?.unplugged = true } }
                else if (gaveUpAt == null && t > pulled + SimBallCamera.LATENCY && it.aim == null) gaveUpAt = t
            }) {
            val after = gaveUpAt?.let { end -> pulledAt?.let { end - it } }
            it.trace.check("Drops the ball within 0.5 s of the last picture", after != null && after < 0.5, "%.2f s".format(after ?: Double.NaN))
        }
    }

    // ---- Autonomous with a slow loop and with little grip

    @Test fun `a 30 ms loop`() = auto(RedPreloadParkFar::class.java, "Off: the control loop takes 30 ms", preloadText, "red", preload, far,
        id = "off-slow-loop", params = SimParams(loopSeconds = 0.030), inHive = 3)

    @Test fun `a stall of 0_15 s every second`() = auto(RedPreloadParkFar::class.java, "Off: a 0.15 s stall every second", preloadText, "red", preload, far,
        id = "off-stalls", params = SimParams(loopStallSeconds = 0.15, loopStallEvery = 1.0), parkInches = 2.0, inHive = 3)

    @Test fun `half the grip`() = auto(RedPreloadParkFar::class.java, "Off: wheels slip at 165 in/s^2", preloadText, "red", preload, far,
        id = "off-low-grip", params = SimParams(gripAccel = 165.0), parkInches = 2.0, inHive = 3)

    @Test fun `half the grip, close park`() = auto(RedPreloadParkClose::class.java, "Off: wheels slip at 165 in/s^2, close park", preloadText, "red", preload, close,
        id = "off-low-grip-close", params = SimParams(gripAccel = 165.0), wallSpeed = 12.0, obstacleContacts = 1, parkInches = 2.0, inHive = 3)

    @Test fun `auto dog with a slow loop and stalls`() = auto(RedAutoDogTest::class.java, "Off: auto dog, 30 ms loop with 0.15 s stalls", chaseText, "red", preload, close,
        id = "off-dog-slow-loop", balls = chaseBalls(false), params = SimParams(loopSeconds = 0.030, loopStallSeconds = 0.15, loopStallEvery = 1.0),
        inHive = 3) {
        it.trace.check("Collected 3 balls with the auto dog", it.world.pickups == 3, "${it.world.pickups}")
    }

    // ---- TeleOp

    /** Runs [script] once per loop; it sets the gamepads from the time. */
    private fun teleOp(
        id: String, title: String, description: String, start: SimPose, seconds: Double,
        balls: List<SimBall> = emptyList(), hiveCamera: Boolean = false, ballCamera: Boolean = false,
        params: SimParams = SimParams(), contacts: Int = 0, automaticMode: Boolean = false,
        script: SimTeleOp.(Double) -> Unit, checks: SimTeleOp.(SimTrace) -> Unit,
    ) {
        val world = SimWorld(params, start, balls)
        withTeleOpStart(start) {
            SimTeleOp(world, hiveCamera, ballCamera, automaticMode).use { op ->
                val trace = SimTrace(id, title, description, "BioBuzzTeleOp", "none", world)
                while (world.t < seconds) {
                    op.script(world.t)
                    op.loop()
                    trace.record(op.stage, op.shooter.targetRpm, op.aim)
                }
                op.checks(trace)
                trace.check("Touched the HIVE frame or a FLOWER at most $contacts times", world.obstacleContacts <= contacts,
                    "%d times, hardest %.0f in/s".format(world.obstacleContacts, world.hardestObstacleHit))
                op.close()
                val off = world.motors.values.all { it.power == 0.0 }
                trace.check("Every motor is off after stop", off, if (off) "off" else "power left on")
                finish(trace)
            }
        }
    }

    @Test fun `teleop drives turns and shoots`() {
        var shotAt: SimPose? = null
        teleOp("teleop-drive", "TeleOp: drive, turn, shoot", "Left stick forward, right, right stick turn, then the right bumper for the preload.",
            // Starts right of the HIVE frame: from (30, 30) the strafe ran into its bars, and from (60, 25) into the right one, at 38 in/s.
            SimPose(110.0, 10.0, Math.PI / 2), 12.0,
            script = { t ->
                g1.left_stick_y = if (t < 1.0) -0.6f else 0f
                // Still strafing when the shot starts, so that the hold has something to do.
                g1.left_stick_x = if (t in 1.5..2.5 || t in 4.2..5.0) 0.6f else 0f
                g1.right_stick_x = if (t in 3.0..3.6) 0.5f else 0f
                g1.right_bumper = t in 5.0..9.0
                if (g1.right_bumper && shotAt == null) shotAt = world.pose
                if (t in 0.99..1.0) assertTrue("forward is +y here", world.pose.y > 45 && abs(world.pose.x - 110) < 1)
                if (t in 2.95..3.0) assertTrue("right is +x here", world.pose.x > 125)
            }) { trace ->
            val hold = checkNotNull(shotAt)
            trace.check("Right stick turns clockwise", world.pose.h < Math.PI / 2 - 0.3, "%.0f deg".format(Math.toDegrees(world.pose.h) - 90))
            trace.check("Fired the preload", world.shots == preload, "${world.shots}")
            trace.check("Held its place while shooting", hypot(world.pose.x - hold.x, world.pose.y - hold.y) < 1.0,
                "%.2f in".format(hypot(world.pose.x - hold.x, world.pose.y - hold.y)))
            trace.check("Shooter off after release", shooter.targetRpm == 0.0, "%.0f RPM target".format(shooter.targetRpm))
        }
    }

    @Test fun `teleop manual power shot waits three seconds`() {
        teleOp("teleop-manual", "TeleOp: manual-power shot", "Holds Y: fixed power, and the feed opens after 3 seconds without checking the speed.",
            SimPose(40.0, 40.0, 0.0), 8.0, script = { t ->
                g1.y = t > 0.5 && t < 6.0
                if (t in 0.5..3.4) assertEquals("no ball before the 3 s timer", 0, world.shots)
            }) { trace -> trace.check("Fired the preload", world.shots == preload, "${world.shots}") }
    }

    private val dogText = "Holds gamepad 2 A. The camera finds the balls and the robot drives onto them. The driver then takes over with the stick while A is still held."

    @Test fun `teleop auto dog collects and gives the sticks back`() {
        var letGo: SimPose? = null
        // The balls are left of the HIVE frame, whose bars the dog does not know about.
        teleOp("teleop-dog", "TeleOp: auto dog", dogText,
            SimPose(30.0, 30.0, Math.PI / 4), 12.0, ballCamera = true,
            params = SimParams(preload = 0), // With a full hopper the robot would push the last ball ahead of it.
            balls = listOf(SimBall(1, 'Y', 24.0, 56.0), SimBall(2, 'B', 22.0, 80.0), SimBall(3, 'Y', 30.0, 100.0)),
            script = { t ->
                g2.a = t > 0.5
                g1.left_stick_y = if (t > 11.0) -0.5f else 0f
                if (t > 11.0 && letGo == null) letGo = world.pose
            }) { trace ->
            trace.check("Collected all 3 balls", world.pickups == 3, "${world.pickups}")
            val moved = checkNotNull(letGo).inverse() * world.pose
            trace.check("The stick takes over at once", moved.x > 20, "%.0f in forward".format(moved.x))
        }
    }

    @Test fun `Sideswipe auto dog stops at the third occupied beam`() {
        teleOp("sideswipe-chase", "Sideswipe: collect the third ball",
            "The third beam fills with G2 A held. The chase must leave the next ball alone.",
            SimPose(24.0, 20.0, Math.PI / 2), 7.0, ballCamera = true, automaticMode = true,
            params = SimParams(preload = 2),
            balls = listOf(SimBall(1, 'Y', 24.0, 50.0), SimBall(2, 'Y', 24.0, 100.0)),
            script = { t -> g2.a = t > 0.5 }) { trace ->
            trace.check("Collected only one ball", world.pickups == 1, "${world.pickups}")
            trace.check("Stopped before the next ball", world.pose.y < 75 && world.stopped, "y = ${world.pose.y}")
            trace.check("Drive and intake power are off", world.motors.values.all { it.power == 0.0 }, "G2 A held")
        }
    }

    /** A full robot cannot collect. It used to push the ball on to the far wall; it now stops, and works again after a shot. */
    @Test fun `teleop auto dog stops pushing a ball when the robot is full`() {
        var touchedAt: SimPose? = null
        var stoppedAt: SimPose? = null
        var said: String? = null
        teleOp("teleop-dog-full", "TeleOp: auto dog with a full robot",
            "Holds gamepad 2 A with 4 balls on board. The robot pushes the ball for 2 s and stops. The driver lets go, shoots, and holds A again.",
            SimPose(24.0, 20.0, Math.PI / 2), 22.0, ballCamera = true, balls = listOf(SimBall(1, 'Y', 24.0, 50.0), SimBall(2, 'Y', 24.0, 100.0)),
            script = { t ->
                g2.a = t in 0.5..9.0 || t > 14.0
                g1.right_bumper = t in 9.5..13.5
                val ball = world.balls.firstOrNull()
                if (touchedAt == null && ball != null && ball.y > 50.5) touchedAt = world.pose
                if (t in 8.0..8.9) {
                    if (stoppedAt == null) stoppedAt = world.pose
                    said = telemetry["Auto dog (hold G2 A)"]
                    if (t > 8.5) check(world.motors.values.all { it.power == 0.0 }) { "something still runs after the chase gave up" }
                }
            }) { trace ->
            val pushed = checkNotNull(stoppedAt).y - checkNotNull(touchedAt).y
            trace.check("Pushed the ball less than 40 in, not to the wall", pushed in 1.0..40.0 && world.hardestWallHit == 0.0, "%.0f in".format(pushed))
            trace.check("Says why it stopped", said?.contains("does not go in") == true, said ?: "nothing")
            // The intake feeds the shot, so it takes in the ball that waits in front of it as soon as there is room.
            trace.check("Fired the 4 balls and the one that waited", world.shots == 5, "${world.shots}")
            trace.check("Then chased and collected the next ball", world.pickups == 2, "${world.pickups}")
        }
    }

    /**
     * Found by the HIVE frame (the scenario before it was moved): the balls are inside the frame, or behind a bar, and the dog
     * drove straight at them from (30, 30), met the bar end at (46, 51) at 25 in/s and collected nothing. It now has no aim
     * for any of them: the robot does not move and does not touch the frame.
     */
    @Test fun `teleop auto dog leaves balls behind the HIVE frame's bars alone`() {
        teleOp("teleop-dog-frame", "TeleOp: auto dog, balls behind the HIVE frame's bars", dogText,
            SimPose(30.0, 30.0, Math.PI / 4), 12.0, ballCamera = true,
            params = SimParams(preload = 0),
            balls = listOf(SimBall(1, 'Y', 60.0, 55.0), SimBall(2, 'B', 75.0, 85.0), SimBall(3, 'Y', 45.0, 85.0)),
            script = { t -> g2.a = t > 0.5 }) { trace ->
            trace.check("Collected nothing and never touched the frame", world.pickups == 0 && world.obstacleContacts == 0,
                "${world.pickups} balls, ${world.obstacleContacts} contacts")
        }
    }

    /** A ball between the side frames is reached along y and collected; one next to it behind the left bar is left alone. */
    @Test fun `teleop auto dog collects a ball between the side frames`() {
        teleOp("teleop-dog-between", "TeleOp: auto dog, ball between the side frames", dogText,
            SimPose(70.75, 20.0, Math.PI / 2), 10.0, ballCamera = true,
            params = SimParams(preload = 0),
            balls = listOf(SimBall(1, 'Y', 70.75, 60.0), SimBall(2, 'Y', 30.0, 70.0)),
            script = { t -> g2.a = t > 0.5 }) { trace ->
            trace.check("Collected the ball between the frames", world.pickups == 1, "${world.pickups}")
            trace.check("Left the ball behind the bar alone", world.balls.any { it.id == 2 }, "ball 2")
        }
    }

    @Test fun `teleop locks onto the hive while driving`() {
        teleOp("teleop-hive", "TeleOp: HIVE heading lock", "Dpad right turns the lock on; the driver keeps strafing. Uses the simulated Limelight.",
            SimPose(35.0, 30.0, Math.toRadians(20.0)), 7.0, hiveCamera = true,
            script = { t ->
                g1.dpad_right = t in 0.5..0.6
                g1.left_stick_x = if (t in 2.5..5.0) 0.3f else 0f
            }) { trace ->
            val half = SimWorld.FIELD / 2
            // The blue HIVE's upper cell, from the same field model the OpMode aims with.
            val cell = checkNotNull(org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim.upperCell(
                org.firstinspires.ftc.teamcode.teleop.vision.HiveColor.BLUE, 0.0)).point
            val bearing = atan2(cell.y / 0.0254 + half - world.pose.y, cell.x / 0.0254 + half - world.pose.x)
            trace.check("Faces the upper CELL within 4 deg", world.headingErrorTo(bearing) < 4, "%.1f deg off".format(world.headingErrorTo(bearing)))
            trace.check("Kept strafing with the driver", world.pose.y < 28 || world.pose.x > 40, "%.0f, %.0f in".format(world.pose.x, world.pose.y))
        }
    }

    // ---- The simulator itself

    @Test fun `the same run gives the same trace`() {
        fun once() = SimAuto(RedAutoDogTest::class.java, balls = chaseBalls(false)).run("a", "b", "red").trace.toJson()
        assertEquals(once(), once())
    }
}
