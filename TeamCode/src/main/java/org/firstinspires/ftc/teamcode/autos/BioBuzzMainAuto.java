package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

/**
 * Runs a Routine step by step: drive, shoot, wait. Poses are red alliance; blue is the red pose turned 180 degrees
 * about the field center. Pedro inches, field 141.5 x 141.5, heading in degrees CCW from +x.
 * Compiled against the Pedro Pathing source (core), never run on a robot.
 */
public abstract class BioBuzzMainAuto extends OpMode {
    // ---- tune these ----
    /** The simulator's step time limits are for its robot; allow this much longer on the real one. */
    private static final double TIMEOUT_SCALE = 1.5;
    /** A shot gets flywheel spin-up plus up to 5 s of feeding (3 balls take 4-5 s), whatever the sim's limit was. */
    private static final double SHOOT_TIMEOUT_SEC = 7.0;
    /** With no camera hook, wait at most this long for the raised CELL's tags instead of the sim's 8-14 s. */
    private static final double VISION_FALLBACK_SEC = 2.5;
    private static final double AUTO_SEC = 30.0;
    private static final double FIELD_IN = 141.5;   // the field is 141.5 in square; center 70.75
    /** A PUSH shorter than this just sits still with the intake on for its time limit instead of following a tiny
     *  path into the wall (a sub-inch path makes Pedro fight the wall and jitter). */
    private static final double PUSH_MIN_IN = 3.0;
    /** Before every shot the robot drives straight forward (intake side, which faces the wall at every shot pose)
     *  until it stops moving against the wall, then shoots. Flip the sign if it drives away from the wall. */
    private static final double WALL_TOUCH_POWER = 0.35;
    /** Light forward push while shooting so the robot stays against the wall. */
    private static final double WALL_HOLD_POWER = 0.10;
    /** Give up looking for the wall after this long and shoot anyway. */
    private static final double WALL_TOUCH_TIMEOUT_SEC = 2.0;
    /** "Stopped against the wall" = slower than this (in/s), checked after WALL_TOUCH_MIN_SEC of pushing. */
    private static final double WALL_STALL_SPEED = 2.0;
    private static final double WALL_TOUCH_MIN_SEC = 0.3;

    /** false = drive the paths only, with the shooter and intake left alone (for a first test on the field). */
    private static final boolean USE_MECHANISMS = true;

    protected abstract Routine routine();
    protected abstract boolean isBlue();

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private Mechanisms mech;
    private Routine routine;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private int index = -1;
    private boolean forcedPark = false;
    private boolean done = false;
    private boolean pushInPlace = false;
    private boolean touchingWall = false;   // SHOOT: still driving into the wall, not shooting yet
    private double shootStartSec = 0;       // SHOOT: step time when the wall touch ended and shooting started

    private Pose pose(double x, double y, double headingDeg) {
        return isBlue() ? poseFactory.of(FIELD_IN - x, FIELD_IN - y, headingDeg + 180) : poseFactory.of(x, y, headingDeg);
    }

    @Override
    public void init() {
        routine = routine();
        follower = Constants.create(hardwareMap);
        follower.setPose(pose(routine.startX, routine.startY, routine.startHeadingDeg));
        follower.update();
        mech = USE_MECHANISMS ? new RobotMechanisms(hardwareMap) : new NoMechanisms();
    }

    @Override
    public void start() {
        autoTimer.reset();
        mech.spinUpShooter();
        advance();
    }

    @Override
    public void loop() {
        follower.update();
        mech.update();
        if (!done) tick();
        AutoStep s = (index >= 0 && index < routine.steps.size()) ? routine.steps.get(index) : null;
        telemetry.addData("routine", routine.name + (isBlue() ? " BLUE" : " RED"));
        telemetry.addData("step", s == null ? "done" : (index + 1) + "/" + routine.steps.size() + "  " + s.label + "  " + s.type);
        telemetry.addData("time", "%.1f s (step %.1f s)", autoTimer.seconds(), stepTimer.seconds());
        telemetry.addData("pose", "x %.1f  y %.1f  h %.0f", follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("mechanisms", mech.status());
        if (touchingWall) telemetry.addData("wall", "driving into wall before shooting");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (mech != null) mech.stopAll();
    }

    // ---- step runner ----
    private void tick() {
        int last = routine.steps.size() - 1;
        if (!forcedPark && index < last && autoTimer.seconds() >= AUTO_SEC - routine.finishAtSec) {
            forcedPark = true;
            leave(routine.steps.get(index));
            enter(last);
            return;
        }
        AutoStep s = routine.steps.get(index);
        if (finished(s)) { leave(s); advance(); }
    }

    private void advance() {
        if (index + 1 >= routine.steps.size()) { done = true; mech.stopShooting(); return; }
        enter(index + 1);
    }

    private void enter(int i) {
        index = i;
        AutoStep s = routine.steps.get(i);
        stepTimer.reset();
        mech.intake(s.intake);
        pushInPlace = false;
        switch (s.type) {
            case PUSH:
                Pose here = follower.pose(), target = pose(s.x, s.y, s.headingDeg);
                if (Math.hypot(target.x() - here.x(), target.y() - here.y()) < PUSH_MIN_IN) {
                    pushInPlace = true;
                    break;
                }
                // fall through: a real push drives like a DRIVE
            case DRIVE:
                Path p = pathTo(s);
                if (p != null) startFollowing(p);
                break;
            case SHOOT:
                touchingWall = true;
                follower.manual(WALL_TOUCH_POWER, 0, 0);
                break;
            default:
                break;
        }
    }

    private void leave(AutoStep s) {
        if (s.type == AutoStep.Type.SHOOT) {
            mech.stopShooting();
            touchingWall = false;
            follower.stop();
        }
    }

    private boolean finished(AutoStep s) {
        double t = stepTimer.seconds();
        switch (s.type) {
            case PUSH:
                if (pushInPlace) return (s.intake && mech.hopperFull()) || t >= s.timeoutSec;
                // fall through
            case DRIVE:
                return !followerBusy() || (s.intake && mech.hopperFull()) || t > s.timeoutSec * TIMEOUT_SCALE;
            case SHOOT:
                if (touchingWall) {
                    double speed = Math.hypot(follower.velocity().vx, follower.velocity().vy);
                    if ((t >= WALL_TOUCH_MIN_SEC && speed < WALL_STALL_SPEED) || t >= WALL_TOUCH_TIMEOUT_SEC) {
                        touchingWall = false;
                        shootStartSec = t;
                        follower.manual(WALL_HOLD_POWER, 0, 0);
                        mech.startShooting(s.count);
                    }
                    return false;
                }
                return mech.shootingDone() || t - shootStartSec > SHOOT_TIMEOUT_SEC;
            case WAIT:
                return t >= s.timeoutSec;
            case WAIT_TIP:
                return mech.tipLanded() || t >= s.timeoutSec;
            case WAIT_CELL_AUDIENCE:
                return mech.seesRaisedCell(false) || t >= (mech.hasVision() ? s.timeoutSec : Math.min(s.timeoutSec, VISION_FALLBACK_SEC));
            case WAIT_CELL_REAR:
                return mech.seesRaisedCell(true) || t >= (mech.hasVision() ? s.timeoutSec : Math.min(s.timeoutSec, VISION_FALLBACK_SEC));
            default:
                return true;
        }
    }

    /** A line to each via point and then the target. The heading turns the short way on each piece. Null if already there. */
    private Path pathTo(AutoStep s) {
        Pose from = follower.pose();
        List<Pose> chain = new ArrayList<>();
        for (double[] v : s.via) chain.add(pose(v[0], v[1], v[2]));
        chain.add(pose(s.x, s.y, s.headingDeg));
        List<Path> parts = new ArrayList<>();
        Pose a = from;
        double h = from.heading();
        for (Pose b : chain) {
            if (Math.hypot(b.x() - a.x(), b.y() - a.y()) < 0.5) continue;   // too short to be a path
            double turn = Math.atan2(Math.sin(b.heading() - h), Math.cos(b.heading() - h));
            parts.add(Paths.line(a, b).linear(h, h + turn));
            h += turn;
            a = b;
        }
        if (parts.isEmpty()) return null;
        return parts.size() == 1 ? parts.get(0) : Paths.path(parts.toArray(new Path[0]));
    }

    private void startFollowing(Path path) { follower.follow(path); }
    private boolean followerBusy() { return follower.isBusy(); }
}
