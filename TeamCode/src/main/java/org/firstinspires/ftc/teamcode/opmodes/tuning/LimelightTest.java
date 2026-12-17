package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TICKS_IN_A_REV;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Camera;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;
import org.firstinspires.ftc.teamcode.globals.TagPoses;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Shows what the Limelight sees. Doesn't move anything and doesn't use a gamepad.
 *
 * Press INIT, then turn the turret by hand. The turret angle comes from the turret encoder,
 * the same way ShooterSubsystem reads it. Pick the cluster in FTC Dashboard
 * (http://192.168.43.1:8080/dash) under Configuration > LimelightTest > CLUSTER.
 */
@Config
@TeleOp(name = "Limelight Test", group = "Test")
public class LimelightTest extends LinearOpMode {

    public enum Cluster { RED_SCORING, RED_AUDIENCE, BLUE_AUDIENCE, BLUE_SCORING }
    public GoBildaPinpointDriver odo;
    public static Cluster CLUSTER = Cluster.RED_AUDIENCE;
    Follower follower;

    public static boolean relocalize = false;

    @Override
    public void runOpMode() {
        Telemetry tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        RobotHardware robot = new RobotHardware(this);
        follower = Constants.create(hardwareMap);
        Camera camera = new Camera(robot.limelight);
        camera.init();
        follower.setPose(new Pose(70.5, 70.5, 0));


        //turret encoder is plugged into shooter motor 2's port. Same setup as ShooterSubsystem.init()
        DcMotorEx turretEncoder = robot.shooterMotor2;
        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        double turretOffset = RobotConstants.turretRawOldPos;

        Cluster last = null;
        long switchStartMs = 0;
        long switchTookMs = -1;

        while (!isStopRequested()) {
            follower.update();
            //turret angle, same math as ShooterSubsystem.update()
            double turretRaw = turretEncoder.getCurrentPosition() + turretOffset;
            //save it, so ShooterSubsystem starts from the right angle in the next OpMode
            RobotConstants.turretRawOldPos = turretRaw;
            double turretDeg = turretRaw / TICKS_IN_A_REV * 360;

            if (CLUSTER == null) CLUSTER = Cluster.RED_AUDIENCE;
            Cluster selected = CLUSTER;
            if (selected != last) {
                last = selected;
                switchStartMs = System.currentTimeMillis();
                switchTookMs = -1;
            }
            //RED_AUDIENCE -> "RED AUDIENCE", the name Camera and TagPoses use
            String name = selected.name().replace('_', ' ');

            Pose pose = camera.relocalize(name, TagPoses.get(name), Math.toRadians(turretDeg));
            Pose cameraPose = camera.getCameraPose(name, TagPoses.get(name), Math.toRadians(turretDeg));

            boolean ready = camera.lookFor(name);
            if (ready && switchTookMs < 0) {
                switchTookMs = System.currentTimeMillis() - switchStartMs;
            }

            if (relocalize) {
                follower.setPose(pose);
                relocalize = false;
            }

            LLResult result = robot.limelight.getLatestResult();
            tele.addData("Limelight", camera.isConnected() ? "connected" : "NOT CONNECTED");
            tele.addData("Robot Pos", follower.pose());
            tele.addData("Looking for", name);
            tele.addData("Switch", ready ? "done in " + switchTookMs + " ms" : "waiting...");
            tele.addData("Turret", "%.1f deg (encoder %.0f)", turretDeg, turretRaw);
            tele.addData("Sees", camera.describe(name));


            if (pose != null) {
                tele.addData("Robot x", "%.1f", pose.x());
                tele.addData("Robot y", "%.1f", pose.y());
                tele.addData("Robot heading", "%.1f deg", Math.toDegrees(pose.heading()));
                tele.addData("isTipped", camera.isTipped(name));
                tele.addData("Camera pose", cameraPose);
            }
            tele.update();
            sleep(20);
        }
    }
}
