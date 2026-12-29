package org.firstinspires.ftc.teamcode.teleop.vision

import android.util.Log
import com.pedropathing.math.Pose
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import org.firstinspires.ftc.teamcode.teleop.TeleOpTestRig
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName
import org.firstinspires.ftc.teamcode.autodog.ballCamera
import org.firstinspires.ftc.teamcode.autodog.AutoDogTuning
import org.firstinspires.ftc.teamcode.autodog.BallVisionProcessor
import org.firstinspires.ftc.teamcode.autodog.FieldFrame
import org.firstinspires.ftc.teamcode.autodog.FrameBalls
import org.firstinspires.ftc.teamcode.autodog.PixelDetection
import org.firstinspires.ftc.teamcode.autodog.Projector
import org.firstinspires.ftc.vision.VisionPortal
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.mockito.Mockito.mock
import org.mockito.Mockito.mockConstruction
import org.mockito.Mockito.mockStatic
import org.mockito.Mockito.verifyNoInteractions
import org.mockito.Mockito.`when`
import kotlin.math.cos
import kotlin.math.sin

/**
 * The ball chase of the main TeleOp, from detections to drive powers. The detections are where
 * the real camera model puts balls that lie at known spots, so an aim at the right spot means
 * that the pose, the start placement and the tracker agree.
 */
class TeleOpAutoDogTest {
    private var clock = 10.0
    private var frame: FrameBalls? = null
    private var seq = 0L
    private val processor = mock(BallVisionProcessor::class.java).also {
        `when`(it.latest).thenAnswer { frame }
    }
    private val dog = TeleOpAutoDog(processor, null) { clock }

    /** Where the robot really is, in the tracker frame (m, from a FIELD corner). */
    private class Robot(val x: Double, val y: Double, val theta: Double) {
        /** The spot [ahead] and [left] of the robot's center. */
        fun spot(ahead: Double, left: Double) =
            (x + cos(theta) * ahead - sin(theta) * left) to (y + sin(theta) * ahead + cos(theta) * left)
    }

    // AutoDogTuning is one object for the whole test run: pin what matters here and put it back.
    private val savedStart = Triple(AutoDogTuning.startXInches, AutoDogTuning.startYInches, AutoDogTuning.startHeadingDeg)
    private val savedMode = AutoDogTuning.chaseMode

    private val savedAvoidFrame = AutoDogTuning.avoidFrame

    // The FIELD's center is between the HIVE frame's bars and these balls lie across them: the chase is tested here, not the frame.
    @Before fun startAtTheCenter() {
        startAt(0.0, 0.0, 0.0)
        AutoDogTuning.avoidFrame = false
    }

    @After fun restoreTuning() {
        AutoDogTuning.avoidFrame = savedAvoidFrame
        startAt(savedStart.first, savedStart.second, savedStart.third)
        AutoDogTuning.chaseMode = savedMode
    }

    private fun startAt(x: Double, y: Double, headingDeg: Double) {
        AutoDogTuning.startXInches = x
        AutoDogTuning.startYInches = y
        AutoDogTuning.startHeadingDeg = headingDeg
    }

    /** The camera takes a frame now, from [robot], with a ball at each of [balls]. */
    private fun shoot(robot: Robot, vararg balls: Pair<Double, Double>, color: Char = 'Y') {
        val radius = 1.4 * FieldFrame.INCH
        val camera = Projector(AutoDogTuning.intrinsics(), AutoDogTuning.mount(), radius, 4.0)
        camera.setPose(robot.x, robot.y, robot.theta)
        val seen = balls.map { (x, y) ->
            val px = checkNotNull(camera.fieldToPixel(x, y, radius)) { "ball at $x, $y is not in view" }
            PixelDetection(px[0], px[1], color)
        }
        frame = FrameBalls(++seq, clock, true, 0.0, 1.0, seen, emptyList())
    }

    /** [frames] camera frames 20 ms apart, each followed by a TeleOp loop that reads [pose]. */
    private fun run(frames: Int, robot: Robot, pose: Pose, vararg balls: Pair<Double, Double>) = repeat(frames) {
        clock += 0.015
        shoot(robot, *balls)
        clock += 0.005
        dog.update(pose)
    }

    private val center = Robot(HALF_FIELD, HALF_FIELD, 0.0)
    private val zero = Pose(0.0, 0.0, 0.0)

    private fun start() {
        dog.reset()
        dog.update(zero) // the first loop: there is a pose from before the first frame
    }

    @Test fun `the aim is where the detected ball lies`() {
        val (x, y) = center.spot(0.9, 0.2)
        start()
        run(10, center, zero, x to y)
        val aim = checkNotNull(dog.aim)
        assertEquals(x, aim.x, 0.01)
        assertEquals(y, aim.y, 0.01)
        assertEquals(0.92, aim.distance, 0.01)
        assertEquals('Y', aim.color)
        assertEquals("ball #1 Y, 0.92 m away", dog.describeTarget())
    }

    @Test fun `the pose from zero is placed at the start pose, turned by the start heading`() {
        // Started facing +y: 12 in forward of the start is +y and 6 in to its left is -x.
        startAt(-20.0, -30.0, 90.0)
        val robot = Robot((72 - 26) * FieldFrame.INCH, (72 - 18) * FieldFrame.INCH, Math.PI / 2 + 0.3)
        val pose = Pose(12.0, 6.0, 0.3)
        val (x, y) = robot.spot(0.9, 0.0)
        dog.reset()
        dog.update(pose)
        run(10, robot, pose, x to y)
        val aim = checkNotNull(dog.aim)
        assertEquals(x, aim.x, 0.01)
        assertEquals(y, aim.y, 0.01)
        assertEquals("distance from the placed robot", 0.9, aim.distance, 0.01)
        // The chase law uses the placed pose too: this ball is dead ahead.
        val power = checkNotNull(dog.chasePower())
        assertTrue("forward ${power.forward}", power.forward > 0.1)
        assertEquals(0.0, power.turn, 0.02)
        assertEquals(0.0, power.left, 0.02)
    }

    @Test fun `a frame from before START is not evidence of a ball`() {
        val ball = center.spot(0.9, 0.0)
        shoot(center, ball)
        start() // in the same instant, so only its sequence number tells that the frame is old
        assertEquals("no camera frame yet", dog.describeTarget())
        // A ball counts from its third frame on; with the old frame it would from the second new one.
        run(2, center, zero, ball)
        assertNull(dog.aim)
        assertEquals("nothing to chase", dog.describeTarget())
        run(1, center, zero, ball)
        assertNotNull(dog.aim)
    }

    @Test fun `the same frame read in many loops counts once`() {
        start()
        run(1, center, zero, center.spot(0.9, 0.0))
        repeat(10) {
            clock += 0.01
            dog.update(zero)
        }
        assertNull(dog.aim)
    }

    @Test fun `a stalled camera leaves nothing to chase until frames come again`() {
        val ball = center.spot(0.9, 0.0)
        start()
        run(10, center, zero, ball)
        clock += AutoDogTuning.maxTargetAgeS - 0.01
        dog.update(zero)
        assertNotNull("not stale yet", dog.aim)
        clock += 0.02
        dog.update(zero)
        assertNull(dog.aim)
        assertNull(dog.chasePower())
        assertEquals("nothing to chase", dog.describeTarget())
        run(1, center, zero, ball)
        assertNotNull(dog.aim)
    }

    @Test fun `a frame older than every known pose is not used`() {
        clock = 9.0
        val old = center.spot(0.9, 0.0)
        dog.reset()
        shoot(center, old)
        clock = 10.0
        dog.update(zero)
        assertEquals("no camera frame yet", dog.describeTarget())
        run(3, center, zero, old)
        // Such a frame later on does not undo that there were good ones.
        frame = FrameBalls(++seq, 9.0, true, 0.0, 1.0, emptyList(), emptyList())
        clock += 1.0
        dog.update(zero)
        assertNull("it does not keep the aim fresh", dog.aim)
        assertEquals("nothing to chase", dog.describeTarget())
    }

    @Test fun `the chase drives and turns toward the ball`() {
        start() // both balls are close enough (strafeRadius) for the robot to strafe as well
        run(10, center, zero, center.spot(0.5, 0.2))
        val left = checkNotNull(dog.chasePower())
        dog.reset()
        run(10, center, zero, center.spot(0.5, -0.2))
        val right = checkNotNull(dog.chasePower())
        assertTrue("forward ${left.forward}, ${right.forward}", left.forward > 0.05 && right.forward > 0.05)
        assertTrue("+turn is counterclockwise: ${left.turn}, ${right.turn}", left.turn > 0.1 && right.turn < -0.1)
        assertTrue("+left: ${left.left}, ${right.left}", left.left > 0.1 && right.left < -0.1)
    }

    @Test fun `the tuning is read at reset, not before and not after`() {
        AutoDogTuning.chaseMode = "nectar"
        assertEquals("nectar", dog.chaseModeLabel)
        start()
        AutoDogTuning.chaseMode = "ball"
        assertEquals("nectar", dog.chaseModeLabel)
        run(10, center, zero, center.spot(0.9, 0.0))
        assertNull("POLLEN is no aim in the nectar mode", dog.aim)
        start()
        run(10, center, zero, center.spot(0.9, 0.0))
        assertNotNull(dog.aim)
    }

    @Test fun `reset forgets the balls`() {
        start()
        run(10, center, zero, center.spot(0.9, 0.0))
        assertNotNull(dog.aim)
        dog.reset()
        assertNull(dog.aim)
        assertNull(dog.chasePower())
        dog.update(zero)
        assertNull(dog.aim)
        assertEquals("no camera frame yet", dog.describeTarget())
    }

    @Test fun `pose recovery keeps the mode selected at START`() {
        AutoDogTuning.chaseMode = "nectar"
        start()
        AutoDogTuning.chaseMode = "ball"
        dog.update(null)
        dog.update(zero)
        run(10, center, zero, center.spot(0.9, 0.0))
        assertEquals("nectar", dog.chaseModeLabel)
        assertNull(dog.aim)
    }

    @Test fun `pose loss forgets the old ball timer but preserves a latched push stop`() {
        val saved = AutoDogTuning.autoPickupDistanceM
        try {
            AutoDogTuning.autoPickupDistanceM = 1.0
            start()
            fun detect() = run(10, center, zero, center.spot(0.9, 0.0))
            detect()
            assertNotNull(dog.chasePower())
            dog.update(null)
            clock += AutoDogTuning.pushStopS + 0.2
            dog.update(zero)
            detect()
            assertNotNull("the new ball starts a new push interval", dog.chasePower())
            clock += AutoDogTuning.pushStopS + 0.2
            detect()
            assertNull(dog.chasePower())
            assertTrue(dog.gaveUp)
            dog.update(null)
            dog.update(zero)
            detect()
            assertNull(dog.chasePower())
            dog.released()
            assertNotNull(dog.chasePower())
        } finally {
            AutoDogTuning.autoPickupDistanceM = saved
        }
    }

    @Test fun `Pinpoint recovery waits for a new camera frame after the outage`() {
        val rig = TeleOpTestRig(autoDog = dog, useMatchDefault = true).apply { start() }
        val pinpoint = rig.hardware.get(GoBildaPinpointDriver::class.java, "pinpoint")
        val target = center.spot(0.9, 0.0)
        rig.op.gamepad2.a = true
        fun tick() {
            clock += 0.015
            shoot(center, target)
            clock += 0.005
            rig.frame()
        }
        try {
            rig.frame()
            repeat(10) { tick() }
            assertNotNull(dog.chasePower())
            `when`(pinpoint.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.CALIBRATING)
            tick()
            clock += 0.4
            `when`(pinpoint.deviceStatus).thenReturn(GoBildaPinpointDriver.DeviceStatus.READY)
            rig.frame()
            assertNull(dog.chasePower())
            repeat(10) { tick() }
            assertNotNull(dog.chasePower())
        } finally { rig.op.onStop() }
    }

    @Test fun `update before reset does nothing`() {
        dog.updateCameraLock()
        run(10, center, zero, center.spot(0.9, 0.0))
        assertNull(dog.aim)
        assertNull(dog.chasePower())
        assertEquals("no camera frame yet", dog.describeTarget())
        verifyNoInteractions(processor)
    }

    @Test fun `without a camera in the configuration there is no auto dog`() {
        assertNull(TeleOpAutoDog.open(mock(HardwareMap::class.java)))
    }

    @Test fun `cam takes priority with the legacy name as a fallback`() {
        val map = mock(HardwareMap::class.java)
        val cam = mock(WebcamName::class.java)
        val legacy = mock(WebcamName::class.java)
        `when`(map.tryGet(WebcamName::class.java, "globalShutter")).thenReturn(legacy)
        assertEquals(legacy, map.ballCamera())
        `when`(map.tryGet(WebcamName::class.java, "cam")).thenReturn(cam)
        assertEquals(cam, map.ballCamera())
    }

    /** [TeleOpAutoDog.open] with a webcam in the configuration that throws [failure] when it is opened. */
    private fun openFailingWith(failure: Throwable): TeleOpAutoDog? {
        nu.pattern.OpenCV.loadLocally()
        val webcam = mock(WebcamName::class.java)
        val hardwareMap = mock(HardwareMap::class.java)
        `when`(hardwareMap.tryGet(WebcamName::class.java, "cam")).thenReturn(webcam)
        return mockStatic(Log::class.java).use {
            mockConstruction(VisionPortal.Builder::class.java) { builder, _ ->
                `when`(builder.setCamera(webcam)).thenThrow(failure)
            }.use { builders ->
                TeleOpAutoDog.open(hardwareMap).also { assertEquals("it tried to open", 1, builders.constructed().size) }
            }
        }
    }

    @Test fun `a camera that fails to open leaves the TeleOp without the auto dog`() {
        assertNull(openFailingWith(IllegalStateException("no such device")))
        assertNull("a driver library that does not load", openFailingWith(UnsatisfiedLinkError("no camera driver")))
    }

    private companion object {
        const val HALF_FIELD = 72 * FieldFrame.INCH
    }
}
