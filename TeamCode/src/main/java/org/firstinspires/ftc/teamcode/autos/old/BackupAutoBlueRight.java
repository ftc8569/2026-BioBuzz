package org.firstinspires.ftc.teamcode.autos.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "Backup Blue Right", group = "Backup")
public class BackupAutoBlueRight extends BioBuzzBackupAuto {
    public BackupAutoBlueRight() {
        this(System::nanoTime);
    }

    BackupAutoBlueRight(LongSupplier nanoTime) {
        super(true, 133.7, 74.7, 180, 360, 35.5, nanoTime);
    }
}
