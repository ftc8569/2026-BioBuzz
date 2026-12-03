package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Subsytem.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsytem.ShooterSubsystem;

/**
 * The autonomous's intake and shooter, built on the TeleOp's subsystems (same motors, same PID shooter).
 *
 * How it works, copied from BioBuzzTeleOp / FeedControls:
 *  - Shooting: the flywheels run at SHOOTER_FRACTION in VELOCITY_PID mode and the intake runs the whole time. The blocker
 *    stays closed until ShooterSubsystem.feedReady (or SPINUP_FALLBACK_SEC), then stays open while the balls feed. There is no ball sensor, so a shot
 *    of N balls (at most MAX_BALLS) feeds for N * FEED_SEC_PER_BALL seconds (counted from when feeding starts).
 *  - Collecting: flywheels off, intake on, blocker forced closed. The blocker is only ever open while shooting.
 *  - Otherwise: flywheels pre-spin so a shot is ready on arrival; the intake stays off.
 * Not tested on a robot. TODO tune the numbers below.
 */
public class RobotMechanisms implements Mechanisms {
    /** Flywheel speed as a fraction of ShooterSubsystem.MAX_MOTOR_RPM (6000). 0.585 = 3510 RPM, the auto shot that was
     *  measured as 0.78 back when MAX_MOTOR_RPM was 4500. TeleOp's default preset is 0.66 (3960 RPM). */
    private static final double SHOOTER_FRACTION = 0.585;
    /** Intake power while shooting: full power to push the balls up into the flywheels. */
    private static final double FEED_POWER = 1.0;
    private static final double INTAKE_POWER = 1.0;
    /** The robot holds at most 3 balls. */
    public static final int MAX_BALLS = 3;
    /** Emptying 3 balls takes 4-5 s (measured), so about 1.5 s per ball; 4.5 s for a full load. */
    private static final double FEED_SEC_PER_BALL = 1.5;
    /** If the flywheels never report "at speed" (PID target too high, encoder issue), open the blocker after this anyway. */
    private static final double SPINUP_FALLBACK_SEC = 2.0;

    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime shootTimer = new ElapsedTime();
    private boolean intakeOn = false;
    private boolean spin = false;
    private boolean feeding = false;
    private boolean feedStarted = false;
    private double feedSeconds = 0;
    private String status = "idle";

    public RobotMechanisms(HardwareMap hardwareMap) {
        intake = new IntakeSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
    }

    @Override public void intake(boolean on) { intakeOn = on; }
    @Override public void spinUpShooter() { spin = true; }

    @Override
    public void startShooting(int balls) {
        feeding = true;
        feedStarted = false;
        shootTimer.reset();
        feedSeconds = Math.min(balls, MAX_BALLS) * FEED_SEC_PER_BALL;
    }

    @Override public void stopShooting() { feeding = false; feedStarted = false; }

    @Override
    public void stopAll() {
        feeding = false;
        intakeOn = false;
        spin = false;
        shooter.setManualBlockerOpen(false);
        shooter.setBlockerOverride(false);
        shooter.setFlywheelPower(0.0);
        intake.setPower(0.0);
        status = "stopped";
    }

    @Override
    public boolean shootingDone() {
        return feeding && feedStarted && feedTimer.seconds() >= feedSeconds;
    }

    @Override
    public void update() {
        if (feeding) {
            // Shooting: the intake always runs. The blocker holds the balls until the flywheels are at speed
            // (or the fallback time passes), then stays open for the whole feed.
            shooter.updateShot(SHOOTER_FRACTION, ShooterSubsystem.ControlMode.VELOCITY_PID);
            if (!feedStarted && (shooter.getFeedReady() || shootTimer.seconds() >= SPINUP_FALLBACK_SEC)) {
                feedStarted = true;
                feedTimer.reset();
            }
            shooter.setBlockerOverride(feedStarted);
            intake.setPower(FEED_POWER);
            status = feedStarted ? "feeding" : "intake on, blocker closed, waiting for flywheel speed";
        } else if (intakeOn) {
            // Collecting: blocker forced closed so balls can't go out the shooter.
            shooter.setFlywheelPower(0.0);
            shooter.setBlockerOverride(false);
            intake.setPower(INTAKE_POWER);
            status = "collecting";
        } else if (spin) {
            shooter.updateShot(SHOOTER_FRACTION, ShooterSubsystem.ControlMode.VELOCITY_PID);
            shooter.setBlockerOverride(false);
            intake.setPower(0.0);
            status = "flywheel spinning";
        } else {
            shooter.setFlywheelPower(0.0);
            shooter.setBlockerOverride(false);
            intake.setPower(0.0);
            status = "idle";
        }
    }

    @Override public String status() {
        return status
                + " | rpm " + Math.round(shooter.getMeasuredRpm1()) + "/" + Math.round(shooter.getMeasuredRpm2())
                + " target " + Math.round(shooter.getTargetRpm())
                + " | fly pwr " + String.format("%.2f/%.2f", shooter.getFlywheelPower1(), shooter.getFlywheelPower2())
                + " | ready " + shooter.getFeedReady()
                + " | blocker " + (shooter.getBlockerOpen() ? "OPEN" : "closed")
                + String.format(" (%.2f)", shooter.getBlockerCommandedPosition())
                + " | " + shooter.getSpeedStatus();
    }
}
