package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp(name = "ShooterSubsystemTuner", group = "Tuning")
public class ShooterSubsystemTuner extends LinearOpMode {
    public static boolean AIM_AT_GOAL = false; // false = set angles by hand, true = tune distances (turret aims itself)
    public static double VELOCITY = 0;         // ticks/sec, 0 = off
    public static double TURRET_ANGLE = 0;     // degrees, used when AIM_AT_GOAL is false
    public static double HOOD_ANGLE = 30;      // degrees
    public static String ALLIANCE = "BLUE";    // same string your other OpModes pass in
    public static double intake, transfer, blocker;

    private static final Pose START_POSE = new Pose(70.5, 70.5, 0); // where the robot sits when you press init

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        RobotHardware robot = RobotHardware.getInstance(this);
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        ShooterSubsystem shooter = new ShooterSubsystem(robot, ALLIANCE);
        IntakeSubsystem intakeSubsystem = new IntakeSubsystem(robot);
        shooter.init();

        waitForStart();
        while (opModeIsActive()) {
            follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            if(gamepad1.xWasPressed())
                follower.setPose(new Pose(7.90265, 7.25, Math.toRadians(90)));
            if(gamepad1.yWasPressed())
                follower.setPose(new Pose(7.90265, 141.5-7.25, Math.toRadians(270)));
            if(gamepad1.aWasPressed())
                follower.setPose(new Pose(141.5-7.90265, 7.25, Math.toRadians(90)));
            if(gamepad1.bWasPressed())
                follower.setPose(new Pose(141.5-7.90265, 141.5-7.25, Math.toRadians(270)));
            follower.update();
            robot.blockerServo.setPosition(blocker);
            if (AIM_AT_GOAL) shooter.aimAt(follower.pose());
            else shooter.setTargetTurretAngle(TURRET_ANGLE);
            shooter.setTargetVelocity(VELOCITY);
            shooter.setHoodAngle(HOOD_ANGLE);
            shooter.update();
            intakeSubsystem.setPower(intake, transfer);
            telemetry.addData("target velocity", VELOCITY);
            telemetry.addData("velocity", shooter.getVelocity());
            telemetry.addData("target turret", shooter.getTargetTurretAngle());
            telemetry.addData("turret (encoder)", shooter.getTurretAngle());
            telemetry.addData("turret servo position", shooter.getTurretServoPosition());
            telemetry.addData("distance", shooter.getDistance());
            telemetry.addData("current aim", shooter.getCurrentTag());
            telemetry.update();
        }
    }
}