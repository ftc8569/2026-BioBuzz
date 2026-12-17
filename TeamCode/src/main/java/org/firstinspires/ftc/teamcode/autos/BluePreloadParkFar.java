package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "BluePreloadParkFar")
public class BluePreloadParkFar extends PreloadParkAuto {
    public BluePreloadParkFar() {
        this(System::nanoTime);
    }

    BluePreloadParkFar(LongSupplier nanoTime) {
        super(true, Parking.FAR, nanoTime);
    }
}
