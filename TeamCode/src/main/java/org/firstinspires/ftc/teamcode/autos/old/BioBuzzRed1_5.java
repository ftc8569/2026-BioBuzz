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

/** Shoot, collect from the corner, return for the second feed, then park. */
@Autonomous(name = "BioBuzzRed1.5")
public class BioBuzzRed1_5 extends GuardedAuto {
    private Path pickupPath;
    private Path returnPath;
    private Path parkPath;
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
        firstShotPose = pose(58.4934, 9.0389, -90.0);
        // Curve away from the wall as the 18 in chassis turns toward the corner balls.
        Pose pickup = pose(13.5, 13.5, -165.0);
        Pose collectionControl = pose(34.0, 22.0, 0.0);
        // Return to the near side of the HIVE. The old far-wall approach ran through a FLOWER.
        secondShotPose = pose(58.5, 12.0, -90.0);
        Pose park = pose(14.5, 108.0, 4.3906);

        initializeShooter(nanoTime);
        initializeIntake();
        // Limit approach speed near the corner so the intake can collect without a wall strike.
        initializeFollower(firstShotPose, 28.0);
        follower.holdEnd.set(true);
        setPhase("INIT path construction");
        pickupPath = Paths.curve(firstShotPose, collectionControl, pickup).linear(firstShotPose, pickup);
        returnPath = Paths.curve(pickup, collectionControl, secondShotPose).linear(pickup, secondShotPose);
        // Cross toward the loading zone before the HIVE bar, then pass between it and the side wall.
        parkPath = Paths.curve(secondShotPose, pose(26.0, 18.0, 0.0), pose(21.0, 45.0, 0.0),
                pose(21.0, 94.0, 0.0), park).linear(secondShotPose, park);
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
                followPath(pickupPath, 1.0),
                followPath(returnPath, 0.0),
                shoot(blue ? AutoShotTuning.blueCollectionSecondDegrees : AutoShotTuning.redCollectionSecondDegrees,
                        secondShotPose),
                new NullCommand(),
                followPath(parkPath, 0.0)));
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
        return new FollowPathCommand(follower, path, () -> !follower.isBusy(), intake, intakePower,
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
