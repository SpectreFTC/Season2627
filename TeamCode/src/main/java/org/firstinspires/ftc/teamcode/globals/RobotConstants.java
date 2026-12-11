package org.firstinspires.ftc.teamcode.globals;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConstants {
    //intake
    public static double intakePowerWhileIntaking = 1;
    public static double transferPowerWhileIntaking = 1;
    public static double intakePowerWhileEjecting = -1;
    public static double transferPowerWhileEjecting = 1;
    public static double intakePowerWhileHolding = 0.2;
    public static double transferPowerWhileHolding = 0.1;
    public static double intakePowerWhileShooting = 1;
    public static double transferPowerWhileShooting = -0.9;
    public static double flowerServoPosDown = 0.42;
    public static double flowerServoPosUp = 0.95;
    //shooter
    public static double kV = 0.005134;
    public static double kS = 1.15;
    public static double SHOOTER_kP = 0.07565;
    public static double SHOOTER_kI = 0;
    public static double SHOOTER_kD = 0;
    public static double SHOOTER_I_ZONE;
    public static double SHOOTER_MAX_INTEGRAL_VOLTS;
    public static double hoodServoRange = 25.760525 - 5.252703;
    public static double hoodServoPositionAtCalibration = 0.16;
    public static double hoodServoAngleAtCalibration = 5.252703;
    public static double SHOOTER_DECAY_FACTOR = 1;
    public static double maxServoPos = 0.89;
    public static double NOMINAL_VOLTAGE = 12;
    public static double SHOOTER_VELOCITY_TOLERANCE;
    //turret
    public static double TURRET_kP = 0.07565;
    public static double TURRET_kI = 0;
    public static double TURRET_kD = 0;
    public static double TURRET_KS;
    public static double TURRET_ANGLE_TOLERANCE;
    public static double TICKS_IN_A_REV;
    public static double turretRawOldPos; //at the init() of auto, make sure to define this at 0
    public static double TURRET_MIN_ANGLE = -200, TURRET_MAX_ANGLE = 200;
    public static double TURRET_OFFSET_FORWARD = 0, TURRET_OFFSET_LEFT = 0;
    //camera
    public static double camPitchDeg = 32.337;
    public static double fCamOffset = 7.36;
    public static double lCamOffset = 0;
    public static double tipHeightThreshold = 5.0;
    public static double camHeight = 12.199;
}
