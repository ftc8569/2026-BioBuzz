package org.firstinspires.ftc.teamcode.autos.old;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.SequentialGroup;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.autos.GuardedAuto;

import java.util.function.LongSupplier;

/** Shoot while stationary, follow pedro paths/basicred.pp, then stop. */
@Autonomous(name = "BasicRed Auto")
public class BioBuzzAuto extends GuardedAuto {
    private static final double SHOOTER_PRESET = ShooterSubsystem.DEFAULT_SHOOTER_PRESET;
    private final LongSupplier nanoTime;
    private ShootCommand shot;
    private Path path;

    public BioBuzzAuto() {
        this(System::nanoTime);
    }

    protected BioBuzzAuto(LongSupplier nanoTime) {
        this.nanoTime = nanoTime;
    }

    @Override
    protected void initializeAuto() {
        setPhase("INIT path construction");
        Pose start = startingPose();
        path = buildPath(start);
        initializeFollower(start);
        initializeIntake();
        initializeShooter(nanoTime);
        enableManualCaching();
        telemetry.setMsTransmissionInterval(50);
        setPhase("INIT voltage polling");
        shooter.startVoltagePolling();
        initializeExtras();
    }

    /** Opens what a subclass needs besides the follower, intake and shooter. Runs last in INIT. */
    protected void initializeExtras() {
    }

    /** What the routine does after the preload shot. Default: follow the parking path. */
    protected Command afterShot(Path path) {
        return new FollowPathCommand(follower, path,
                () -> !follower.isBusy(), null, 0.0,
                () -> setPhase("LOOP begin parking path"));
    }

    protected Pose startingPose() {
        return PoseFactory.degrees().of(57.01798561151079, 9.221582733812928, 90);
    }

    protected Path buildPath(Pose start) {
        Pose end = PoseFactory.degrees().of(8.96906474820144, 97.8935251798561, 270);
        // Preserve the export's 90-degree starting pose and 270-degree path heading.
        return Paths.line(start, end).constant(Math.toRadians(270));
    }

    @Override
    protected void startAuto() {
        setPhase("START blocker");
        shooter.startBlockerControl();
        shot = new ShootCommand(follower, shooter, intake, SHOOTER_PRESET, nanoTime::getAsLong,
                () -> telemetry.addData("Auto shot", "Spin-up timed out. Continuing to park."),
                ShootCommand.Profile.PRELOAD);
        setPhase("START Pedro / Pinpoint");
        startRoutine(new SequentialGroup(shot, afterShot(path)));
        telemetry.addData("Auto stage", this::routineStage);
        telemetry.addData("LQR interval (ms)", shooter::getLqrIntervalMs);
        telemetry.addData("LQR frequency (Hz)", shooter::getLqrFrequencyHz);
        telemetry.addData("Shooter target RPM", shooter::getTargetRpm);
        telemetry.addData("Flywheel 1 RPM", shooter::getMeasuredRpm1);
        telemetry.addData("Flywheel 2 RPM", shooter::getMeasuredRpm2);
        telemetry.addData("Feed latched", shooter::getFeedReady);
        telemetry.addData("x", () -> follower.pose().x());
        telemetry.addData("y", () -> follower.pose().y());
        telemetry.addData("heading (deg)", () -> Math.toDegrees(follower.pose().heading()));
    }

    @Override
    protected void updateAuto() {
        setPhase("LOOP Pedro / Pinpoint");
        follower.update();
        setPhase(shot.isDone() ? "LOOP parking path" : "LOOP shooter / feed");
        if (updateRoutine()) stop();
    }

    private String routineStage() {
        if (!getRoutineRunning()) return "DONE";
        return shot.isDone() ? "DRIVING" : "INITIAL_SHOT";
    }
}
