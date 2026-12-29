package org.firstinspires.ftc.teamcode.autos.old;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.autos.GuardedAuto;

import java.util.function.LongSupplier;

/**
 * Backup auto: one straight line from the start pose to the loading zone, ending facing the
 * alliance wall (LEAVE + PARK). No obstacle avoidance.
 * Pedro inches, field 141.5 x 141.5, heading in degrees CCW from +x.
 */
public abstract class BioBuzzBackupAuto extends GuardedAuto {
    // TODO: set to the real robot length in inches.
    protected static final double ROBOT_LENGTH_IN = 18;
    private static final double FIELD_IN = 141.5;
    private static final double RED_PARK_X = 0.16 + 3.5 + ROBOT_LENGTH_IN / 2;

    private final double startX, startY, startHeadingDeg, endHeadingDeg, parkX, parkY;

    private final LongSupplier nanoTime;
    private Path toPark;

    /**
     * Red OpModes pass red coordinates; blue ones pass the 180-degree rotated equivalents.
     * endHeadingDeg is unwrapped (e.g. 180 -> 360) so the turn direction is explicit.
     */
    protected BioBuzzBackupAuto(boolean blue, double startX, double startY, double startHeadingDeg,
                                double endHeadingDeg, double parkY, LongSupplier nanoTime) {
        this.nanoTime = nanoTime;
        this.startX = startX;
        this.startY = startY;
        this.startHeadingDeg = startHeadingDeg;
        this.endHeadingDeg = endHeadingDeg;
        this.parkX = blue ? FIELD_IN - RED_PARK_X : RED_PARK_X;
        this.parkY = parkY;
    }

    @Override
    protected void initializeAuto() {
        PoseFactory p = PoseFactory.degrees();
        Pose startPose = p.of(startX, startY, startHeadingDeg);
        Pose parkPose = p.of(parkX, parkY, endHeadingDeg);

        initializeFollower(startPose);
        setPhase("INIT path construction");
        toPark = Paths.line(startPose, parkPose)
                .linear(Math.toRadians(startHeadingDeg), Math.toRadians(endHeadingDeg));
        enableManualCaching();
    }

    @Override
    protected void startAuto() {
        telemetry.addData("x", () -> follower.pose().x());
        telemetry.addData("y", () -> follower.pose().y());
        telemetry.addData("heading (deg)", () -> Math.toDegrees(follower.pose().heading()));
        setPhase("START parking path");
        startRoutine(new FollowPathCommand(follower, toPark, () -> !follower.following(),
                null, 0.0, () -> {}, nanoTime));
    }

    @Override
    protected void updateAuto() {
        setPhase("LOOP Pedro / Pinpoint");
        // Pedro maintains the parked pose until the Driver Station stops the OpMode.
        follower.update();
        if (getRoutineRunning()) updateRoutine();
    }
}
