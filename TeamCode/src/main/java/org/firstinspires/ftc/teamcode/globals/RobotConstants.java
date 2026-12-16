package org.firstinspires.ftc.teamcode.globals;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

@Config
public class RobotConstants {
    //robot
    public static Pose autoPose = new Pose(0, 0, 0);
    //intake
    public static double intakePowerWhileIntaking = -0.8;
    public static double transferPowerWhileIntaking = 0;
    public static double intakePowerWhileEjecting = 1;
    public static double transferPowerWhileEjecting = 1;
    public static double intakePowerWhileHolding = -0.2;
    public static double transferPowerWhileHolding = 0.2;
    public static double intakePowerWhileShooting = -1;
    public static double transferPowerWhileShooting = -0.6;
    public static double flowerServoPosDown = 0.47;
    public static double flowerServoPosUp = 0.9;
    public static double blockerClosed = 0.3;
    public static double blockerOpen = 0.0;
    public static long blockerWaitTime = 500;
    //shooter
    public static double kV = 0.000028;
    public static double kS = 0.18;
    public static double SHOOTER_kP = 0.000515;
    public static double SHOOTER_kI = 0;
    public static double SHOOTER_kD = 0;
    public static double hoodServoRange = 20 - 2; //25.760525
    public static double hoodServoPositionAtCalibration = 0.09;
    public static double hoodServoAngleAtCalibration = 2.7693229;
    public static double NOMINAL_VOLTAGE = 12;
    public static double SHOOTER_VELOCITY_TOLERANCE = 100;
    //turret
    public static double TURRET_MIN_ANGLE = -160, TURRET_MAX_ANGLE = 160;
    public static double TURRET_DEG_PER_SERVO_POS = 240;   // turret degrees across the servo's full 0 → 1 travel
    public static double TURRET_SERVO_POS_AT_ZERO = 0.5 + 4/TURRET_DEG_PER_SERVO_POS; // servo position where the turret faces forward
    public static double TURRET_SERVO2_OFFSET = 0;         // trim so servo 2 agrees with servo 1
    public static double TURRET_ANGLE_TOLERANCE = 5;
    public static double TICKS_IN_A_REV = 8192 * 4; // encoder counts per rev × encoder turns per turret turn
    public static double turretRawOldPos; //at the init() of auto, make sure to define this at 0
    public static double TURRET_OFFSET_FORWARD = 0, TURRET_OFFSET_LEFT = 0;
    //camera
    public static double camPitchDeg = 32.337;
//    public static double fCamOffset = 7.36;
    public static double fCamOffset = 0;

    public static double lCamOffset = 0;
    public static double tipHeightThreshold = 5.0;
    public static double camHeight = 12.199;
    public static double fTurretOffset = 0;
    public static double lTurretOffset = 0;
}
