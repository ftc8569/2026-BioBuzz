package org.firstinspires.ftc.teamcode.autos.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "Backup Red Right", group = "Backup")
public class BackupAutoRedRight extends BioBuzzBackupAuto {
    public BackupAutoRedRight() {
        this(System::nanoTime);
    }

    BackupAutoRedRight(LongSupplier nanoTime) {
        super(false, 7.8, 66.8, 0, 180, 106.0, nanoTime);
    }
}
