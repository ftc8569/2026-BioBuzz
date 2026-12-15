package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.Scheduler;
import org.firstinspires.ftc.teamcode.Subsytem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Shoot, collect on path 1, drive path 2, shoot again, then drive path 3. */
@Autonomous(name = "BioBuzzRed1.5")
public class BioBuzzRed1_5 extends GuardedAuto {
    private Path path1;
    private Path path2;
    private Path path3;
    private Command routine;
    private final PoseFactory poses = PoseFactory.degrees();
    private static final double FIELD_SIZE_IN = 141.5;
    private final boolean blue;

    public BioBuzzRed1_5() {
        this(false);
    }

    protected BioBuzzRed1_5(boolean blue) {
        this.blue = blue;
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

        Scheduler.reset();
        initializeShooter(System::nanoTime);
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
        routine = sequential(
                shoot(),
                followPath(path1, 1.0),
                followPath(path2, 0.0),
                shoot(),
                followPath(path3, 0.0));
        Scheduler.schedule(routine);
        // Iterative OpMode evaluates these retained values when telemetry transmits.
        telemetry.addData("Path state", follower::mode);
        telemetry.addData("X (in)", () -> follower.pose().x());
        telemetry.addData("Y (in)", () -> follower.pose().y());
        telemetry.addData("Heading (deg)", () -> Math.toDegrees(follower.pose().heading()));
    }

    private ShootCommand shoot() {
        return new ShootCommand(follower, shooter, intake, ShooterSubsystem.DEFAULT_SHOOTER_PRESET,
                System::nanoTime, () -> telemetry.addData("Auto shot", "Spin-up timed out. Continuing the route."));
    }

    /** Scope collection to the path and wait for Pedro to finish following before advancing. */
    private Command followPath(Path path, double intakePower) {
        return new CommandBuilder()
                .requiring(follower, intake)
                .setStart(() -> {
                    intake.setPower(intakePower);
                    follower.follow(path);
                })
                .setDone(() -> !follower.following())
                .setEnd(condition -> {
                    intake.setPower(0.0);
                    if (condition != EndCondition.NATURALLY) follower.stop();
                });
    }

    @Override
    protected void updateAuto() {
        setPhase("LOOP collection routine");
        Scheduler.execute();
        setPhase("LOOP Pedro / Pinpoint");
        follower.update();
        if (!Scheduler.isScheduled(routine)) stop();
    }

    @Override
    protected void stopRoutine() {
        try {
            if (routine != null) Scheduler.cancel(routine);
        } finally {
            routine = null;
            Scheduler.reset();
        }
    }
}
