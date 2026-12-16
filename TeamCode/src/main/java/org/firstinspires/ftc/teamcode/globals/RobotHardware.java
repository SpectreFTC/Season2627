package org.firstinspires.ftc.teamcode.globals;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

public class RobotHardware {

    private static RobotHardware instance;

    private final OpMode opMode;
    public final Servo flowerServo, hoodServo, blockerServo;
    public final DcMotorEx intakeMotor, transferMotor, shooterMotor1, shooterMotor2;
    public final DcMotorEx leftFront, rightFront, leftBack, rightBack;
    public final GoBildaPinpointDriver odo;
    public final VoltageSensor voltageSensor;
    public final Servo turretServo1, turretServo2;
    public final Limelight3A limelight;


    public RobotHardware(OpMode opMode) {
        this.opMode = opMode;
        HardwareMap hardwareMap = opMode.hardwareMap;
        leftFront = hardwareMap.get(DcMotorEx.class, "em3");
        rightFront = hardwareMap.get(DcMotorEx.class, "cm2");
        leftBack = hardwareMap.get(DcMotorEx.class, "em0");
        rightBack = hardwareMap.get(DcMotorEx.class, "cm3");
        leftFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.FORWARD);
        rightFront.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.REVERSE);
        shooterMotor1 = hardwareMap.get(DcMotorEx.class, "cm0");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "cm1");
        shooterMotor2.setDirection(DcMotor.Direction.FORWARD);
        shooterMotor1.setDirection(DcMotor.Direction.REVERSE);
        shooterMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor = hardwareMap.get(DcMotorEx.class, "em2");
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        transferMotor = hardwareMap.get(DcMotorEx.class, "em1");
        flowerServo = hardwareMap.get(Servo.class, "cs4");
        hoodServo = hardwareMap.get(Servo.class, "cs3");
        blockerServo = hardwareMap.get(Servo.class, "cs0");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "ei0");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        // Turret servos are now position-mode servos: set cs1 and cs2 to "Servo" in the robot configuration.
        turretServo1 = hardwareMap.get(Servo.class, "cs2");
        turretServo2 = hardwareMap.get(Servo.class, "cs1");
        // Mirror-image mounting: servo 2 runs the opposite way. Remove this line if calibration shows it's wrong.
        limelight = hardwareMap.get(Limelight3A.class, "Webcam1");
    }


    // Rebuilt for every new OpMode: the SDK resets motor and servo directions at the start of each OpMode.
    public static RobotHardware getInstance(OpMode opMode) {
        if (opMode == null) {
            return null;
        }
        if (instance == null || instance.opMode != opMode) {
            instance = new RobotHardware(opMode);
        }
        return instance;
    }
}