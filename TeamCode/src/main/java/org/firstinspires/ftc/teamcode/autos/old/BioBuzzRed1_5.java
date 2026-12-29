package org.firstinspires.ftc.teamcode.autos.old;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.NullCommand;

import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.autos.GuardedAuto;
import org.firstinspires.ftc.teamcode.autos.AutoShotTuning;

import java.util.function.LongSupplier;

/** Shoot, collect on path 1, drive path 2, shoot again, then drive path 3. */
@Autonomous(name = "BioBuzzRed1.5")
public class BioBuzzRed1_5 extends GuardedAuto {
    private Path path1;
    private Path path2;
    private Path path3;
    private Pose firstShotPose;
    private Pose secondShotPose;
    private final PoseFactory poses = PoseFactory.degrees();
    private static final double FIELD_SIZE_IN = 141.5;
    private final boolean blue;
    private final LongSupplier nanoTime;

    public BioBuzzRed1_5() {
        this(false);
    }

    protected BioBuzzRed1_5(boolean blue) {
        this(blue, System::nanoTime);
    }

    BioBuzzRed1_5(boolean blue, LongSupplier nanoTime) {
        this.blue = blue;
        this.nanoTime = nanoTime;
    }

    /** Match the backup autos' 180-degree alliance rotation about field center. */
    private Pose pose(double x, double y, double headingDegrees) {
        return poses.of(blue ? FIELD_SIZE_IN - x : x, blue ? FIELD_SIZE_IN - y : y,
                headingDegrees + (blue ? 180.0 : 0.0));
    }

    @Override
    protected void initializeAuto() {
        Pose startPose = pose(58.4934, 9.0389, -90.0);
        Pose path1End = pose(10.7034, 8.5727, -165.0);
        Pose path1Control1 = pose(34.4053, 12.9376, 0.0);
        Pose path2Start = pose(10.7034, 8.5727, -115.0);
        Pose path2End = pose(58.1696, 132.804, 90.0);
        Pose path2Control1 = pose(64.9361, 49.5595, 0.0);
        Pose path2Control2 = pose(-0.2438, 135.2562, 0.0);
        Pose path2Control3 = pose(63.3781, 115.8686, 0.0);
        Pose path3End = pose(12.3128, 115.8693, 4.3906);
        Pose path3Control1 = pose(57.986, 119.3084, 0.0);
        firstShotPose = startPose;
        secondShotPose = path2End;

        initializeShooter(nanoTime);
        initializeIntake();
        initializeFollower(startPose);
        follower.holdEnd.set(false);
        setPhase("INIT path construction");
        path1 = Paths.curve(startPose, path1Control1, path1End).linear(startPose, path1End);
        path2 = Paths.curve(path2Start, path2Control1, path2Control2, path2Control3, path2End)
                .linear(path2Start, path2End);
        path3 = Paths.curve(path2End, path3Control1, path3End).reverseTangent();
        enableManualCaching();
        setPhase("INIT voltage polling");
        shooter.startVoltagePolling();
    }

    @Override
    protected void startAuto() {
        setPhase("START blocker");
        shooter.startBlockerControl();
        setPhase("START collection routine");
        // Let Pedro update once after each shot releases pose hold, then start the next path.
        startRoutine(new SequentialGroup(
                shoot(blue ? AutoShotTuning.blueCollectionFirstDegrees : AutoShotTuning.redCollectionFirstDegrees,
                        firstShotPose),
                new NullCommand(),
                followPath(path1, 1.0),
                followPath(path2, 0.0),
                shoot(blue ? AutoShotTuning.blueCollectionSecondDegrees : AutoShotTuning.redCollectionSecondDegrees,
                        secondShotPose),
                new NullCommand(),
                followPath(path3, 0.0)));
        // Iterative OpMode evaluates these retained values when telemetry transmits.
        telemetry.addData("Path state", follower::mode);
        telemetry.addData("X (in)", () -> follower.pose().x());
        telemetry.addData("Y (in)", () -> follower.pose().y());
        telemetry.addData("Heading (deg)", () -> Math.toDegrees(follower.pose().heading()));
    }

    private ShootCommand shoot(double targetDegrees, Pose shotPose) {
        return autoShot(nanoTime, () -> telemetry.addData("Auto shot", "Aim or spin-up timed out. Continuing the route."),
                ShootCommand.Profile.COLLECTION, targetDegrees, shotPose);
    }

    private FollowPathCommand followPath(Path path, double intakePower) {
        return new FollowPathCommand(follower, path, () -> !follower.following(), intake, intakePower,
                () -> setPhase("LOOP begin collection route path"), nanoTime, true);
    }

    @Override
    protected void updateAuto() {
        setPhase("LOOP Pedro / Pinpoint");
        follower.update();
        setPhase("LOOP collection routine");
        if (updateRoutine()) stop();
    }
}
