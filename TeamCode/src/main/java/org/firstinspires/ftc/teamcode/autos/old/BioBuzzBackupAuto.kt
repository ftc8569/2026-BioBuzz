package org.firstinspires.ftc.teamcode.autos.old

import com.pedropathing.api.Paths
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.autos.GuardedAuto
import org.firstinspires.ftc.teamcode.autos.RouteGeometry
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand
import java.util.function.LongSupplier

/** Both starts use the same park pose. Keep the direction of the half-turn explicit on blue. */
abstract class BioBuzzBackupAuto(
    private val blue: Boolean, private val left: Boolean, private val clock: LongSupplier
) : GuardedAuto() {
    private lateinit var park: Path

    override fun initializeAuto() {
        val field = RouteGeometry(blue)
        val from = if (left) field.pose(29.4, 133.7, 90.0) else field.pose(7.8, 66.8)
        val to = field.pose(12.66, 106.0, 180.0)
        val start = if (left) (if (blue) -90.0 else 90.0) else (if (blue) 180.0 else 0.0)
        val end = if (blue) (if (left) 0.0 else 360.0) else 180.0
        initializeFollower(from)
        phase = "INIT path construction"
        park = Paths.line(from, to).linear(Math.toRadians(start), Math.toRadians(end))
        enableManualCaching()
    }

    override fun startAuto() {
        addPoseTelemetry()
        phase = "START parking path"
        val drive = checkNotNull(follower)
        startRoutine(FollowPathCommand(drive, park, { !drive.following() }, nanoTime = clock))
    }

    override fun updateAuto() {
        updateFollower()
        if (routineRunning) updateRoutine() // Keep holding the park pose until STOP.
    }
}

@Autonomous(name = "Backup Red Left", group = "Backup")
class BackupAutoRedLeft(clock: LongSupplier = LongSupplier(System::nanoTime)) : BioBuzzBackupAuto(false, true, clock)

@Autonomous(name = "Backup Red Right", group = "Backup")
class BackupAutoRedRight(clock: LongSupplier = LongSupplier(System::nanoTime)) : BioBuzzBackupAuto(false, false, clock)

@Autonomous(name = "Backup Blue Left", group = "Backup")
class BackupAutoBlueLeft(clock: LongSupplier = LongSupplier(System::nanoTime)) : BioBuzzBackupAuto(true, true, clock)

@Autonomous(name = "Backup Blue Right", group = "Backup")
class BackupAutoBlueRight(clock: LongSupplier = LongSupplier(System::nanoTime)) : BioBuzzBackupAuto(true, false, clock)
