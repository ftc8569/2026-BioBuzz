package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "RedPreloadParkClose")
public class RedPreloadParkClose extends PreloadParkAuto {
    public RedPreloadParkClose() {
        this(System::nanoTime);
    }

    RedPreloadParkClose(LongSupplier nanoTime) {
        super(false, Parking.CLOSE, nanoTime);
    }
}
