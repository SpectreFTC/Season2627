package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Camera;
import org.firstinspires.ftc.teamcode.globals.TagPoses;

/** Shows what the Limelight sees. Doesn't move anything. */
@TeleOp(name = "Limelight Test", group = "Test")
public class LimelightTest extends LinearOpMode {

    private static final String[] NAMES = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};

    @Override
    public void runOpMode() {
        Camera camera = new Camera(hardwareMap.get(Limelight3A.class, "limelight"));
        camera.init();

        while (!isStopRequested()) {
            telemetry.addData("Limelight", camera.isConnected() ? "connected" : "NOT CONNECTED");
            for (String name : NAMES) {
                telemetry.addData(name, camera.describe(name));
                Pose pose = camera.relocalize(name, TagPoses.get(name));
                if (pose != null) {
                    telemetry.addData("  robot", "x %.1f  y %.1f  heading %.1f",
                            pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                    telemetry.addData("  isTipped", camera.isTipped(name));
                }
            }
            telemetry.update();
            sleep(20);
        }
    }
}