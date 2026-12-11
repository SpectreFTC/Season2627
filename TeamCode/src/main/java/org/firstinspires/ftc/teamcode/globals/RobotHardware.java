package org.firstinspires.ftc.teamcode.globals;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class RobotHardware {

    private static RobotHardware instance;

    private final OpMode opMode;
    public final Servo flowerServo, hoodServo, blockerServo;
    public final DcMotorEx intakeMotor, transferMotor, shooterMotor1, shooterMotor2;
    public final DcMotorEx leftFront, rightFront, leftBack, rightBack;
    public final GoBildaPinpointDriver odo;
    public final VoltageSensor voltageSensor;
    public final CRServo turretServo1, turretServo2;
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
        shooterMotor2.setDirection(DcMotor.Direction.REVERSE);
        shooterMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor = hardwareMap.get(DcMotorEx.class, "em2");
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        transferMotor = hardwareMap.get(DcMotorEx.class, "em3");
        flowerServo = hardwareMap.get(Servo.class, "cs2");
        hoodServo = hardwareMap.get(Servo.class, "cs1");
        blockerServo = hardwareMap.get(Servo.class, "cs0");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "ei0");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        turretServo1 = hardwareMap.get(CRServo.class, "cs3");
        turretServo2 = hardwareMap.get(CRServo.class, "cs4");
        limelight = hardwareMap.get(Limelight3A.class, "Webcamx1");

    }


    //copied from off season repo
    public static RobotHardware getInstance(OpMode opMode) {
        if (opMode == null) {
            return null;
        }
        if (instance == null) {
            instance = new RobotHardware(opMode);
        }
        return instance;
    }
}