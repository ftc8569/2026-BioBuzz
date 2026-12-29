package org.firstinspires.ftc.teamcode.autos.old;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.function.LongSupplier;

@Autonomous(name = "Backup Blue Left", group = "Backup")
public class BackupAutoBlueLeft extends BioBuzzBackupAuto {
    public BackupAutoBlueLeft() {
        this(System::nanoTime);
    }

    BackupAutoBlueLeft(LongSupplier nanoTime) {
        super(true, 112.1, 7.8, -90, 0, 35.5, nanoTime);
    }
}
