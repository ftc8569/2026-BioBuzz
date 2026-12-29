package org.firstinspires.ftc.teamcode.autos.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "Backup Red Left", group = "Backup")
public class BackupAutoRedLeft extends BioBuzzBackupAuto {
    public BackupAutoRedLeft() {
        this(System::nanoTime);
    }

    BackupAutoRedLeft(LongSupplier nanoTime) {
        super(false, 29.4, 133.7, 90, 180, 106.0, nanoTime);
    }
}
