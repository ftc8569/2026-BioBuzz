package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "BluePreloadParkClose")
public class BluePreloadParkClose extends PreloadParkAuto {
    public BluePreloadParkClose() {
        this(System::nanoTime);
    }

    BluePreloadParkClose(LongSupplier nanoTime) {
        super(true, Parking.CLOSE, nanoTime);
    }
}
