package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "RedPreloadParkFar")
public class RedPreloadParkFar extends PreloadParkAuto {
    public RedPreloadParkFar() {
        this(System::nanoTime);
    }

    RedPreloadParkFar(LongSupplier nanoTime) {
        super(false, Parking.FAR, nanoTime);
    }
}
