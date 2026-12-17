package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.globals.RobotConstants;

import java.util.Arrays;
import java.util.List;

@Config
public class Camera implements Subsystem{

    //---- Dashboard knob (Configuration > Camera) ----
    //botHeading = camHeading + TURRET_SIGN * turretAngle. With your numbers the camera heading goes
    //DOWN when the turret reading goes UP, so this has to be +1. If the heading gets WORSE when you
    //turn the turret, set it to -1.
    public static double TURRET_SIGN = 1;

    private final Limelight3A limelight;
    private static final long MAX_AGE_MS = 100;
    //position in this list = limelight pipeline number
    private static final List<String> NAMES =
            Arrays.asList("RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING");
    //pipeline the limelight was last told to run, -1 = none yet
    private int pipeline = -1;
    private long lastSwitchMs = 0;
    private static final long RETRY_MS = 2000;

    private static class Cluster {
        int tags;
        double x, y, z;
        double yaw; //radians, already corrected for cam pitch
        double r4, r5, r6; //raw row direction from the script, for telemetry
    }
    public Camera(Limelight3A limelight) {
        this.limelight = limelight;
    }

    /**
     * Picks which cluster the limelight looks for. It only sees one at a time, so stay on one
     * name until you're done with it. Call it every loop: it only sends when something changed.
     * Returns true once results for that cluster are coming in, even if no tags are visible.
     */
    public boolean lookFor(String name) {
        int wanted = NAMES.indexOf(name);
        if (wanted < 0) return false;

        boolean ready = freshOutput(name) != null;
        long now = System.currentTimeMillis();
        //ask again if it never switched, like after the limelight lost power and rebooted
        if (wanted != pipeline || (!ready && now - lastSwitchMs > RETRY_MS)) {
            pipeline = wanted;
            lastSwitchMs = now;
            //own thread so a slow answer can't stall the drive loop
            new Thread(() -> limelight.pipelineSwitch(wanted)).start();
        }
        return ready;
    }

    //null if the result is old, or came from a different cluster's pipeline
    private double[] freshOutput(String name) {
        int slot = NAMES.indexOf(name);
        LLResult result = limelight.getLatestResult();
        if (slot < 0 || result == null || result.getStaleness() > MAX_AGE_MS) return null;
        double[] out = result.getPythonOutput();
        //the script sends 1 to 4 in the last spot to say which cluster it is
        return Math.round(out[7]) == slot + 1 ? out : null;
    }

    private Cluster findTag(String name) {
        double[] out = freshOutput(name);
        if (out == null || out[0] < 1) return null;

        Cluster c = new Cluster();
        c.tags = (int) out[0];
        c.x = out[1];
        c.y = out[2];
        c.z = out[3];
        c.r4 = out[4];
        c.r5 = out[5];
        c.r6 = out[6];

        //the row of tags is always level, so once cam pitch is taken out its direction is the yaw
        double pitch = Math.toRadians(RobotConstants.camPitchDeg);
        double rowRight = out[4];
        double rowForward = out[5] * Math.cos(pitch) - out[6] * Math.sin(pitch);
        c.yaw = Math.atan2(rowForward, rowRight);
        return c;
    }

    private static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    public Pose relocalize(String name, Pose2d tagPose, double turretRad) {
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
        double camHeadingRad = tagPose.getHeading() - tag_heading;
        double botHeadingRad = wrap(camHeadingRad + TURRET_SIGN * turretRad);

        //cam to april tag relative pos
        //correct for cam pitch
        double fr = (y * Math.cos(Math.toRadians(RobotConstants.camPitchDeg))) - (z * Math.sin(Math.toRadians(RobotConstants.camPitchDeg)));
        double lr = -x;

        //camera pos, correcting for heading
        double cx = tagPose.getX() - (fr * Math.cos(camHeadingRad) - lr * Math.sin(camHeadingRad));
        double cy = tagPose.getY() - (fr * Math.sin(camHeadingRad) + lr * Math.cos(camHeadingRad));

        double tx = cx - (RobotConstants.fCamOffset * Math.cos(camHeadingRad) - RobotConstants.lCamOffset * Math.sin(camHeadingRad));
        double ty = cy - (RobotConstants.fCamOffset * Math.sin(camHeadingRad) + RobotConstants.lCamOffset * Math.cos(camHeadingRad));

        //robot pos, correcting for heading (for cam offsets)
        double rx = tx - (RobotConstants.fTurretOffset * Math.cos(botHeadingRad) - RobotConstants.lTurretOffset * Math.sin(botHeadingRad));
        double ry = ty - (RobotConstants.fTurretOffset * Math.sin(botHeadingRad) + RobotConstants.lTurretOffset * Math.cos(botHeadingRad));

        return new Pose(rx, ry, botHeadingRad);
    }

    public Pose getCameraPose(String name, Pose2d tagPose, double turretRad) {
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
        double camHeadingRad = tagPose.getHeading() - tag_heading;

        //cam to april tag relative pos
        //correct for cam pitch
        double fr = (y * Math.cos(Math.toRadians(RobotConstants.camPitchDeg))) - (z * Math.sin(Math.toRadians(RobotConstants.camPitchDeg)));
        double lr = -x;

        //camera pos, correcting for heading
        double cx = tagPose.getX() - (fr * Math.cos(camHeadingRad) - lr * Math.sin(camHeadingRad));
        double cy = tagPose.getY() - (fr * Math.sin(camHeadingRad) + lr * Math.cos(camHeadingRad));

        return new Pose(cx, cy, turretRad);
    }
    public boolean isTipped(String name) {
        Cluster detection = findTag(name);
        return (detection == null);

    }

    private double heightOf(Cluster c) {
        double pitch = Math.toRadians(RobotConstants.camPitchDeg);
        return RobotConstants.camHeight + c.y * Math.sin(pitch) + c.z * Math.cos(pitch);
    }

    public boolean isConnected() {
        return limelight.isConnected();
    }

    /** One line for telemetry. */
    public String describe(String name) {
        if (freshOutput(name) == null) {
            return "no results from pipeline " + NAMES.indexOf(name) + " (still switching, or wrong script in it)";
        }
        Cluster c = findTag(name);
        if (c == null) return "not seen";
        return String.format("%d/4 tags  x %.1f  y %.1f  z %.1f  yaw %.1f  height %.1f"
                        + "  || pitch used %.1f  raw row %.2f %.2f %.2f",
                c.tags, c.x, c.y, c.z, Math.toDegrees(c.yaw), heightOf(c),
                RobotConstants.camPitchDeg, c.r4, c.r5, c.r6);
    }

    @Override
    public void update() {

    }

    @Override
    public void init() {
        pipeline = -1;
        limelight.start();
    }
}