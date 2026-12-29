package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.autos.old.BioBuzzAuto;

import java.util.function.LongSupplier;

/** Two red preload-and-park curves and their alliance rotations. */
public abstract class PreloadParkAuto extends BioBuzzAuto {
    public enum Parking { CLOSE, FAR }

    private final boolean blue;
    private final Parking parking;

    protected PreloadParkAuto(boolean blue, Parking parking, LongSupplier nanoTime) {
        super(nanoTime);
        this.blue = blue;
        this.parking = parking;
    }

    @Override
    protected Pose startingPose() {
        return pose(58.4934, parking == Parking.CLOSE ? 6.6 : 9.0389, -90.0);
    }

    @Override
    protected double aimDegrees() {
        if (blue) return parking == Parking.CLOSE ? AutoShotTuning.blueCloseDegrees : AutoShotTuning.blueFarDegrees;
        return parking == Parking.CLOSE ? AutoShotTuning.redCloseDegrees : AutoShotTuning.redFarDegrees;
    }

    @Override
    protected Path buildPath(Pose start) {
        Pose control1 = pose(10.3025, 9.6131, 0.0);
        Pose control2;
        Pose end;
        if (parking == Parking.CLOSE) {
            control2 = pose(58.2467, 97.8414, 0.0);
            end = pose(11.3267, 94.1791, 90.0);
        } else {
            control2 = pose(57.8311, 121.1131, 0.0);
            end = pose(12.3656, 117.243, -90.0);
        }
        return Paths.curve(start, control1, control2, end).linear(start, end);
    }

    private Pose pose(double x, double y, double headingDegrees) {
        return PoseFactory.degrees().of(blue ? 141.5 - x : x, blue ? 141.5 - y : y,
                headingDegrees + (blue ? 180.0 : 0.0));
    }
}
