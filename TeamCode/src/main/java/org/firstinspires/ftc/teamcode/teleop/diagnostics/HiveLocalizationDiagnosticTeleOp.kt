package org.firstinspires.ftc.teamcode.teleop.diagnostics

import org.firstinspires.ftc.teamcode.diagnostics.TelemetryRefresh
import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.teleop.vision.HiveAutoAim
import org.firstinspires.ftc.teamcode.teleop.vision.HiveColor
import org.firstinspires.ftc.teamcode.teleop.vision.TeleOpVision
import org.firstinspires.ftc.teamcode.vision.SnapScriptBridge
import org.firstinspires.ftc.teamcode.vision.SnapScriptVision

@TeleOp(name = "HIVE and Pinpoint Diagnostic", group = "Test")
class HiveLocalizationDiagnosticTeleOp : LinearOpMode() {
    override fun runOpMode() {
        val pinpoint = hardwareMap.get(GoBildaPinpointDriver::class.java, "pinpoint")
        val localizer = Constants.createPinpointLocalizer(hardwareMap)
        val camera = hardwareMap.tryGet(Limelight3A::class.java, "limelight")?.let(::SnapScriptVision)
        val vision = TeleOpVision(camera)
        try {
            telemetry = JoinedTelemetry(telemetry, PanelsTelemetry.ftcTelemetry)
            vision.start()
            telemetry.addLine("Center the turret before Start. Move the robot by hand.")
            telemetry.update()
            waitForStart()
            if (isStopRequested) return
            localizer.setPose(Pose.zero())
            vision.reset()
            val refresh = TelemetryRefresh()
            while (opModeIsActive()) {
                localizer.update()
                val odometryMillis = SnapScriptBridge.monotonicMillis()
                val pinpointStatus = pinpoint.deviceStatus
                vision.update(
                    localizer.pose(), odometryMillis, projectForAim = true,
                    odometryReady = pinpointStatus == GoBildaPinpointDriver.DeviceStatus.READY
                )
                if (refresh.isDue()) publish(vision, pinpointStatus, localizer.velocity())
                idle()
            }
        } finally {
            vision.stop()
        }
    }

    private fun publish(vision: TeleOpVision, pinpointStatus: GoBildaPinpointDriver.DeviceStatus, velocity: Velocity) {
        val frame = vision.frame
        vision.addTelemetry(telemetry)
        telemetry.addData("Limelight status", frame.status)
        telemetry.addData("Clock uncertainty (ms)", frame.uncertaintyMillis)
        telemetry.addData("Pinpoint status", pinpointStatus)
        telemetry.addData("Pinpoint field pose", vision.odometryFieldPose)
        telemetry.addData("Fused field pose", vision.fusedFieldPose)
        telemetry.addData("Projected Limelight pose", vision.poseForAim)
        telemetry.addData("Pinpoint velocity", velocity)
        frame.packet?.let { packet ->
            telemetry.addData("Blue raised front lip", packet.blueAngle?.let { HiveAutoAim.upperLip(HiveColor.BLUE, it) })
            telemetry.addData("Red raised front lip", packet.redAngle?.let { HiveAutoAim.upperLip(HiveColor.RED, it) })
        }
        telemetry.update()
    }
}
