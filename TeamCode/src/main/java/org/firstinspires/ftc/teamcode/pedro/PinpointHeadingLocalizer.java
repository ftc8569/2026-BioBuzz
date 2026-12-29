package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/** Normalize this robot's observed CW-positive Pinpoint heading at one boundary.
 * X/Y positions and translational velocities are preserved. Do not also negate
 * heading in TeleOp, vision fusion, or dashboard code. */
public final class PinpointHeadingLocalizer implements Localizer {
    private final Localizer sensor;
    private final Runnable checkSample;

    public PinpointHeadingLocalizer(Localizer sensor) {
        this(sensor, () -> {});
    }

    public PinpointHeadingLocalizer(Localizer sensor, Runnable checkSample) {
        this.sensor = sensor;
        this.checkSample = checkSample;
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
    public static double toRobotHeading(double sensorHeading) {
        return wrap(sensorHeading * Constants.PINPOINT_HEADING_DIRECTION);
    }
    public static double toSensorHeading(double robotHeading) {
        return wrap(robotHeading / Constants.PINPOINT_HEADING_DIRECTION);
    }
    @Override public void update() {
        sensor.update();
        checkSample.run();
    }
    @Override public void reset() { sensor.reset(); }
    @Override public void setPose(Pose pose) {
        sensor.setPose(new Pose(pose.x(), pose.y(), toSensorHeading(pose.heading())));
    }
    @Override public MotionState state() {
        MotionState raw = sensor.state();
        Pose p = raw.pose();
        Velocity v = raw.velocity();
        return MotionState.ofVelocity(new Pose(p.x(), p.y(), toRobotHeading(p.heading())),
            new Velocity(v.vx, v.vy, v.omega * Constants.PINPOINT_HEADING_DIRECTION));
    }
}
