package org.firstinspires.ftc.teamcode.autos.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

/** Blue alliance version of the shared BioBuzz autonomous routine. */
@Autonomous(name = "BioBuzz Auto Blue")
public class BioBuzzAutoBlue extends BioBuzzRed1_5 {
    public BioBuzzAutoBlue() {
        super(true);
    }

    BioBuzzAutoBlue(LongSupplier nanoTime) {
        super(true, nanoTime);
    }
}
