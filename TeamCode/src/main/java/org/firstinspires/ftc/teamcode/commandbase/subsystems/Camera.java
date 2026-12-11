package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Arrays;
import java.util.List;

public class Camera implements Subsystem{

    private final Limelight3A limelight;
    private static final int PIPELINE = 0;
    private static final long MAX_AGE_MS = 100;
    private static final List<String> NAMES =
            Arrays.asList("RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING");
    private static final int VALUES_PER_CLUSTER = 7;
    private static class Cluster {
        int tags;
        double x, y, z;
        double yaw; //radians, already corrected for cam pitch
    }
    public Camera(Limelight3A limelight) {
        this.limelight = limelight;
    }
    private Cluster findTag(String name) {
        int slot = NAMES.indexOf(name);
        LLResult result = limelight.getLatestResult();
        if (slot < 0 || result == null || result.getStaleness() > MAX_AGE_MS) return null;

        double[] out = result.getPythonOutput();
        int i = slot * VALUES_PER_CLUSTER;
        if (out[i] < 1) return null;

        Cluster c = new Cluster();
        c.tags = (int) out[i];
        c.x = out[i + 1];
        c.y = out[i + 2];
        c.z = out[i + 3];

        //the row of tags is always level, so once cam pitch is taken out its direction is the yaw
        double pitch = Math.toRadians(RobotConstants.camPitchDeg);
        double rowRight = out[i + 4];
        double rowForward = out[i + 5] * Math.cos(pitch) - out[i + 6] * Math.sin(pitch);
        c.yaw = Math.atan2(rowForward, rowRight);
        return c;
    }

    public Pose relocalize(String name, Pose2d tagPose) {
        Cluster detection = findTag(name);
        if (detection == null) {
            return null;
        }

        double x = detection.x;
        double y = detection.y;
        double z = detection.z;
        double yaw = detection.yaw;

        //multiply by neg 1 if heading is flipped
        double tag_heading = Math.PI + (yaw);
        double botHeadingRad = tagPose.getHeading() - tag_heading;

        //cam to april tag relative pos
        //correct for cam pitch
        double fr = (y * Math.cos(Math.toRadians(RobotConstants.camPitchDeg))) - (z * Math.sin(Math.toRadians(RobotConstants.camPitchDeg)));
        double lr = -x;

        //camera pos, correcting for heading
        double cx = tagPose.getX() - (fr * Math.cos(botHeadingRad) - lr * Math.sin(botHeadingRad));
        double cy = tagPose.getY() - (fr * Math.sin(botHeadingRad) + lr * Math.cos(botHeadingRad));

        //robot pos, correcting for heading (for cam offsets)
        double rx = cx - (RobotConstants.fCamOffset * Math.cos(botHeadingRad) - RobotConstants.lCamOffset * Math.sin(botHeadingRad));
        double ry = cy - (RobotConstants.fCamOffset * Math.sin(botHeadingRad) + RobotConstants.lCamOffset * Math.cos(botHeadingRad));

        return new Pose(rx, ry, botHeadingRad);
    }

    public boolean isTipped(String name) {
        Cluster detection = findTag(name);
        if (detection == null) return true;
        return heightOf(detection) > RobotConstants.tipHeightThreshold;

    }

    private double heightOf(Cluster c) {
        double pitch = Math.toRadians(RobotConstants.camPitchDeg);
        return RobotConstants.camHeight + c.y * Math.sin(pitch) + c.z * Math.cos(pitch);
    }

    @Override
    public void update() {

    }

    @Override
    public void init() {
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
    }

    public boolean isConnected() {
        return limelight.isConnected();
    }

    public String describe(String name) {
        Cluster c = findTag(name);
        if (c == null) return "not seen";
        return String.format("%d/4 tags  x %.1f  y %.1f  z %.1f  yaw %.1f  height %.1f",
                c.tags, c.x, c.y, c.z, Math.toDegrees(c.yaw), heightOf(c));
    }
}

