package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Subsytem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.teleop.BlockerFeedDelay;

import java.util.function.LongSupplier;

/** Shoot while stationary, follow pedro paths/basicred.pp, then stop. */
@Autonomous(name = "BasicRed Auto")
public class BioBuzzAuto extends GuardedAuto {
    private static final double SHOOTER_PRESET = ShooterSubsystem.DEFAULT_SHOOTER_PRESET;
    private static final long FEED_DURATION_NANOS = 2_000_000_000L;
    private enum Stage { INITIAL_SHOT, DRIVING, DONE }
    private Stage stage = Stage.DONE;
    private final LongSupplier nanoTime;
    private AutoShotTiming shotTiming;
    private BlockerFeedDelay blockerFeedDelay;

    public BioBuzzAuto() {
        this(System::nanoTime);
    }

    BioBuzzAuto(LongSupplier nanoTime) {
        this.nanoTime = nanoTime;
    }
    private Path path;

    @Override
    protected void initializeAuto() {
        setPhase("INIT path construction");
        Pose start = startingPose();
        path = buildPath(start);
        initializeFollower(start);
        initializeIntake();
        initializeShooter(nanoTime);
        stage = Stage.DONE;
        enableManualCaching();
        telemetry.setMsTransmissionInterval(50);
        setPhase("INIT voltage polling");
        shooter.startVoltagePolling();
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
        blockerFeedDelay = new BlockerFeedDelay(nanoTime::getAsLong);
        shotTiming = new AutoShotTiming(FEED_DURATION_NANOS, nanoTime.getAsLong());
        stage = Stage.INITIAL_SHOT;
        // Remain stationary while the preload shot spins up and feeds.
        setPhase("START Pedro / Pinpoint");
        follower.stop();
        telemetry.addData("Auto stage", () -> stage);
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
        if (stage == Stage.INITIAL_SHOT) {
            setPhase("LOOP shooter / feed");
            AutoShotTiming.Result result = updateShooting();
            if (result != AutoShotTiming.Result.RUNNING) {
                stopShot();
                if (result == AutoShotTiming.Result.TIMED_OUT) {
                    telemetry.addData("Auto shot", "Spin-up timed out. Continuing to park.");
                }
                setPhase("LOOP begin parking path");
                stage = Stage.DRIVING;
                follower.follow(path);
            }
        } else if (stage == Stage.DRIVING && !follower.isBusy()) {
            stop();
        }
    }

    /** Count two seconds of transfer after spin-up and the blocker-opening delay. */
    private AutoShotTiming.Result updateShooting() {
        shooter.updateShot(SHOOTER_PRESET, ShooterSubsystem.ControlMode.VELOCITY_LQR);
        double requestedPower = shooter.getFeedReady() ? SHOOTER_PRESET : 0.0;
        double transferPower = blockerFeedDelay.apply(requestedPower, shooter.getBlockerOpen());
        AutoShotTiming.Result result = shotTiming.update(nanoTime.getAsLong(), transferPower);
        if (result == AutoShotTiming.Result.RUNNING) intake.setPower(transferPower);
        return result;
    }

    @Override
    protected void stopRoutine() {
        stage = Stage.DONE;
    }
}
