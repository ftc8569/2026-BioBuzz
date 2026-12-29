package org.firstinspires.ftc.teamcode.autodog

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.hardware.attemptCleanup
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem

/** ChaseController uses +left and +CCW; DriveSubsystem.drive uses +strafe right and +turn CW. */
fun DriveSubsystem.driveChase(p: DrivePower) = drive(p.forward, -p.left, -p.turn)

/** Live-tunable from Panels Configurables. Distances in meters unless named. */
@Configurable
object AutoDogTuning {
    @JvmField var kTurn = 1.6
    @JvmField var kForward = 1.2
    @JvmField var kStrafe = 1.5
    // Low caps for first runs on a real robot; raise once the chase looks right.
    @JvmField var maxForward = 0.35
    @JvmField var maxStrafe = 0.25
    @JvmField var maxTurn = 0.40
    @JvmField var intakeOffset = 0.22
    @JvmField var intakePower = 1.0
    @JvmField var searchTurn = 0.25
    /** Stop chasing when the newest camera frame (or laptop target) is older than this (s). */
    @JvmField var maxTargetAgeS = 0.25

    /** Pose Pinpoint is told at init, in the team's center-origin frame (docs/hive-vision.md). */
    @JvmField var startXInches = 0.0
    @JvmField var startYInches = 0.0
    @JvmField var startHeadingDeg = 0.0

    // Ball camera (the global shutter webcam). The mount and resolution are read when
    // START is pressed. Measure the mount on the robot; these are placeholders.
    /**
     * Hold the camera's exposure, gain and white balance once the stream has run for camSettleS,
     * so that the picture does not change with what is in view (see CameraLock). Point the robot
     * at the FIELD in init. A value of 0 below keeps what the camera chose; set one to force it.
     */
    @JvmField var camLock = true
    @JvmField var camSettleS = 1.5
    // 5 ms and gain 205 gave the best picture of 25 settings tried indoors on 2026-12-29. It is not a full
    // tune: the count of balls still changed from frame to frame. At gain 0 the picture is almost black.
    @JvmField var camExposureMs = 5.0
    @JvmField var camGain = 205
    // Fixed, because the autos start facing the wall and the camera would choose from that. 4600 K is what it reported on 2026-12-29.
    @JvmField var camWhiteBalanceK = 4600

    fun cameraLock() = CameraLockSettings(camLock, camSettleS, camExposureMs, camGain, camWhiteBalanceK)

    @JvmField var camWidthPx = 1280
    @JvmField var camHeightPx = 720
    /** Lens ahead of the robot center. */
    @JvmField var camForwardM = 0.15
    /** Lens left of the robot center. */
    @JvmField var camLeftM = 0.0
    /** Lens above the floor. */
    @JvmField var camHeightM = 0.28
    /** Degrees the lens points down from level. */
    @JvmField var camPitchDownDeg = 28.0
    /** Degrees the lens points left of straight ahead. */
    @JvmField var camYawLeftDeg = 0.0
    @JvmField var camRollDeg = 0.0
    /** True when the camera is mounted upside down (the image is turned 180 degrees). */
    @JvmField var camUpsideDown = false
    /** Extra delay between the true exposure and the frame's time stamp (s). */
    @JvmField var captureLatencyS = 0.0
    /** False keeps balls outside the 12 ft field, for a floor where the start pose is not known. */
    @JvmField var gateField = true

    // What to chase. Gamepad 1 dpad left and right step through the modes while the OpMode runs.
    /** ball, pollen, nectar, group, pollen_group or nectar_group. Read when START is pressed. */
    @JvmField var chaseMode = "pollen"
    /** NECTAR to chase in the nectar modes: "RB" both, "R" or "B" one alliance's. */
    @JvmField var nectarColors = "RB"
    /** Keep a ball that is outside the camera's view this long (s). */
    @JvmField var ballMemoryS = 4.0
    /** Forget a ball that should be in view and is not seen for this long (s). */
    @JvmField var ballGoneS = 1.5
    /** A new track this close to a remembered ball is that ball (m). */
    @JvmField var relinkRadiusM = 0.25
    /** Balls with centers closer than this are in one group (m). */
    @JvmField var groupLinkM = 0.30
    /** Beyond this a group is chased at its center; closer, ball by ball (m). */
    @JvmField var groupRangeM = 1.0
    /** Change the aim only for something closer by this (m). */
    @JvmField var switchMarginM = 0.25
    /** A remembered ball counts as in view only within this distance of the robot (m). */
    @JvmField var viewRangeM = 2.5

    // Test stream to a laptop (BioBuzzAutoDog: python autodog_run.py watch). Read at init.
    @JvmField var streamEnabled = true
    @JvmField var streamPort = AutoDogStream.DEFAULT_PORT
    /** Camera frames per second sent as JPEG. Ticks are sent for every frame. */
    @JvmField var streamFps = 4.0
    @JvmField var streamJpegQuality = 80

    // "Auto Dog Diagnostics": the web page on http://<robot>:webPort. Read at init.
    @JvmField var webPort = AutoDogWeb.DEFAULT_PORT
    /** Camera frames per second encoded as JPEG for the page. */
    @JvmField var webFps = 6.0
    @JvmField var webJpegQuality = 80

    /** Never chase a ball within flowerKeepOutM of a FLOWER's center. */
    @JvmField var avoidFlowers = true
    @JvmField var flowerKeepOutM = 0.25
    /** A ball that moves faster than this is not chased until it slows (a ball in the air). 0: off. */
    @JvmField var maxChaseSpeedMps = 2.5

    fun targeting(fieldSize: Double = 144 * FieldFrame.INCH) = TargetingConfig(
        memoryS = ballMemoryS, goneS = ballGoneS, relinkRadius = relinkRadiusM, groupLink = groupLinkM,
        groupRange = groupRangeM, switchMargin = switchMarginM,
        nectarColors = nectarColors.uppercase().toSet().ifEmpty { setOf('R', 'B') },
        keepOut = if (avoidFlowers) FlowerZones.of(fieldSize, flowerKeepOutM) else emptyList(),
        maxChaseSpeed = maxChaseSpeedMps,
    )

    // The chase step of an autonomous routine (ChaseBallsCommand). Read when the chase starts.
    /** The chase takes at most this long. */
    @JvmField var autoChaseBudgetS = 8.0
    /** Seconds of the 30 s autonomous period kept for the drive to the parking spot after the chase. */
    @JvmField var autoParkReserveS = 8.0
    /** The chase ends once this many balls were collected (an estimate, see PickupCounter). 0: no limit. */
    @JvmField var autoMaxBalls = 3
    /**
     * The chase ends when there was nothing to chase for this long. The autos start with the intake
     * and the camera facing the wall, so it must last until the search turn has the FIELD in view.
     */
    @JvmField var autoNoBallS = 5.0
    /** Balls closer than this to the FIELD's center line are not chased (m). */
    @JvmField var autoCenterMarginM = 0.30
    /** Balls closer than this to a wall are not chased (m). */
    @JvmField var autoWallMarginM = 0.15
    /** The chase ends when the robot's center is this far outside the area of the balls (m). */
    @JvmField var autoRobotSlackM = 0.15
    /** A chased ball this close to the robot's center counts as at the intake (m). */
    @JvmField var autoPickupDistanceM = 0.35
    /**
     * Turn power while there is nothing to chase; negative is clockwise, 0 stands still. Both alliances
     * start facing the wall with their own half on the robot's right, so clockwise shows it first.
     */
    @JvmField var autoSearchTurn = -0.25

    /**
     * The chase ends when the robot's center is this close to the FIELD's center line (m), which G402
     * keeps robots behind in AUTO. At least half the robot's length. The autos start 0.31 m from the
     * line, so a value above that ends every chase at once.
     */
    @JvmField var autoCenterClearanceM = 0.28
    /** The robot's center stays this far from a FLOWER's center in an auto (m). 0: do not avoid them. */
    @JvmField var autoFlowerClearanceM = 0.40
    /** The robot's center stays this far from the HIVE's side frames on the floor (m). 0: do not avoid them. */
    @JvmField var autoHiveClearanceM = 0.35
    /** Drive back to the starting pose and launch what was collected before parking. */
    @JvmField var autoSecondShot = true
    /** Seconds kept for that drive and shot, besides autoParkReserveS. */
    @JvmField var autoScoreReserveS = 7.0

    /** The limits of a chase on the own half of the FIELD. */
    fun autoLimits(blue: Boolean): ChaseLimits {
        val area = ChaseArea.ownHalf(blue, autoCenterMarginM, autoWallMarginM)
        return ChaseLimits(
            area = area,
            budgetS = autoChaseBudgetS, maxBalls = autoMaxBalls, noBallS = autoNoBallS,
            robotSlack = autoRobotSlackM, pickupDistance = autoPickupDistanceM, searchTurn = autoSearchTurn,
            robotArea = area.grownBy(autoRobotSlackM).shortOfCenter(blue, autoCenterClearanceM),
        )
    }

    /** Laptop tracker OpMode only: the Limelight pipeline whose stream the laptop reads. */
    @JvmField var limelightPipeline = 0

    fun mount() = CameraMount(
        x = camForwardM, y = camLeftM, z = camHeightM,
        pitchRad = Math.toRadians(camPitchDownDeg),
        yawRad = Math.toRadians(camYawLeftDeg),
        rollRad = Math.toRadians(camRollDeg),
    )

    fun intrinsics() = CameraIntrinsics.GLOBAL_SHUTTER_720P.scaled(camWidthPx, camHeightPx)
}

/**
 * Ball detector thresholds, live-tunable from Panels. HSV on the OpenCV scale
 * (H 0 to 180, S and V 0 to 255). The values are from recordings of real balls with the
 * global shutter camera in indoor evening light (2026-12-02) and in daylight (2026-12-17).
 * Record a run with the test stream under the real lights and run autodog.iterate on it
 * (BioBuzzAutoDog, python/) to retune them against every saved recording at once.
 */
@Configurable
object AutoDogVision {
    @JvmField var yellowHMin = 24
    @JvmField var yellowHMax = 36
    @JvmField var yellowSMin = 78
    @JvmField var yellowVMin = 90
    /**
     * A round blob that touches the image edge gets the circle of its visible outline, not the
     * enclosing circle of what is left of it (see CutBall). False gives the old behavior.
     */
    @JvmField var fitCutBalls = true
    /** A ball with a ball of its color right above or below it is in a FLOWER: it is dropped. See Stacking. */
    @JvmField var dropStacked = true
    /**
     * A second yellow range, yellowSatHMin up to yellowHMin - 1, for saturation from
     * yellowSatSMin: POLLEN in daylight reads hue 21 to 23, where wood is too. Set
     * yellowSatHMin to yellowHMin to turn it off.
     */
    @JvmField var yellowSatHMin = 21
    @JvmField var yellowSatSMin = 190
    /** The brightest part of a blob (90th percentile of V) must reach this; 0 turns the check off. */
    @JvmField var yellowPeakVMin = 205
    /** Red wraps around H = 0: it is 0..redHLowMax plus redHHighMin..180. */
    @JvmField var redHLowMax = 8
    @JvmField var redHHighMin = 170
    @JvmField var redSMin = 140
    @JvmField var redVMin = 70
    @JvmField var redPeakVMin = 135
    @JvmField var blueHMin = 107
    @JvmField var blueHMax = 125
    @JvmField var blueSMin = 140
    @JvmField var blueVMin = 40
    @JvmField var bluePeakVMin = 115

    /**
     * Smallest blob, in full-resolution pixels. The wide lens makes far balls small:
     * at 1280x720 a POLLEN 3 m away is about 9 px across (65 px of area).
     */
    @JvmField var minAreaPx = 40.0
    @JvmField var maxAreaFraction = 0.25
    /** Blob area / enclosing circle area. A full disc is 1, a strip of tape about 0.1. */
    @JvmField var minFill = 0.55
    /** Colors for which a pile of touching balls is kept as one detection (a clump); "" turns it off. */
    @JvmField var clumpColors = "Y"
    /** Smallest clump, in full-resolution pixels. */
    @JvmField var clumpMinAreaPx = 150.0
    /** Clump area / area of its convex hull. */
    @JvmField var clumpMinSolidity = 0.75
    /** Long side / short side of the tightest box around a clump: a longer blob is tape, not balls. */
    @JvmField var clumpMaxAspect = 3.0
    /** Morphological opening kernel (px) that removes specks; 0 turns it off. */
    @JvmField var openPx = 3
    /** Detect on an image shrunk by this factor (1 = full resolution). 2 is faster but halves the range. */
    @JvmField var shrink = 1
}

/**
 * The driver interface shared by both Auto Dog OpModes (gamepad 1):
 *   hold A      chase the target with the intake on; with no target the robot stops.
 *               Releasing A is the dead-man switch.
 *   hold A + B  same, but spin slowly in place while there is no target
 *   sticks      normal manual drive whenever A is not held
 */
class ChaseDriver(private val drive: DriveSubsystem, private val intake: IntakeSubsystem) {
    private val chase = ChaseController()
    var mode = "manual"
        private set
    var power = DrivePower.STOP
        private set

    /** Pose and target are in the tracker field frame (m). target is null when there is nothing fresh to chase. */
    fun step(gamepad: Gamepad, rx: Double, ry: Double, theta: Double, target: Pair<Double, Double>?) {
        val tune = AutoDogTuning
        chase.kTurn = tune.kTurn
        chase.kForward = tune.kForward
        chase.kStrafe = tune.kStrafe
        chase.maxForward = tune.maxForward
        chase.maxStrafe = tune.maxStrafe
        chase.maxTurn = tune.maxTurn
        chase.intakeOffset = tune.intakeOffset

        power = DrivePower.STOP
        var intakePower = 0.0
        when {
            gamepad.a && target != null -> {
                power = chase.compute(rx, ry, theta, target.first, target.second)
                intakePower = tune.intakePower
                mode = "CHASE"
            }
            gamepad.a && gamepad.b -> {
                power = DrivePower(0.0, 0.0, tune.searchTurn)
                mode = "SEARCH"
            }
            gamepad.a -> mode = "HOLD (no target)"
            else -> mode = "manual"
        }
        intake.setPower(intakePower)
        if (mode == "manual") {
            drive.drive(
                -gamepad.left_stick_y.toDouble(),
                gamepad.left_stick_x.toDouble(),
                gamepad.right_stick_x.toDouble(),
            )
        } else {
            drive.driveChase(power)
        }
    }

    /** Writes zero to every motor even if one write throws, like the team TeleOp's safe stop. */
    fun stop() {
        val failure = attemptCleanup(attemptCleanup(null) { drive.forceStop() }) { intake.forceStop() }
        failure?.let { throw it }
    }
}
