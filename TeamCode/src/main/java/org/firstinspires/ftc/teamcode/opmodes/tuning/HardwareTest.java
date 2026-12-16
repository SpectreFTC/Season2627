package org.firstinspires.ftc.teamcode.opmodes.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/**
 * Pick a device in FTC Dashboard > Configuration > HardwareTest.
 *   Motors: set POWER.   Servos: set POSITION.   NONE: nothing runs.
 */
@Config
@TeleOp(name = "Hardware Test", group = "Test")
public class HardwareTest extends OpMode {

    public enum Device {
        NONE,
        leftFront, rightFront, leftBack, rightBack,
        intakeMotor, transferMotor, shooterMotor1, shooterMotor2,
        flowerServo, blockerServo, hoodServo, turretServo1, turretServo2
    }

    public static Device DEVICE = Device.NONE;
    public static double POWER = 0;      // used when a motor is selected
    public static double POSITION = 0.5; // used when a servo is selected

    private RobotHardware r;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        r = RobotHardware.getInstance(this);
    }

    @Override
    public void loop() {
        r.leftFront.setPower(DEVICE == Device.leftFront ? POWER : 0);
        r.rightFront.setPower(DEVICE == Device.rightFront ? POWER : 0);
        r.leftBack.setPower(DEVICE == Device.leftBack ? POWER : 0);
        r.rightBack.setPower(DEVICE == Device.rightBack ? POWER : 0);
        r.intakeMotor.setPower(DEVICE == Device.intakeMotor ? POWER : 0);
        r.transferMotor.setPower(DEVICE == Device.transferMotor ? POWER : 0);
        r.shooterMotor1.setPower(DEVICE == Device.shooterMotor1 ? POWER : 0);
        r.shooterMotor2.setPower(DEVICE == Device.shooterMotor2 ? POWER : 0);

        double pos = Range.clip(POSITION, 0, 1);
        switch (DEVICE) {
            case flowerServo: r.flowerServo.setPosition(pos); break;
            case blockerServo: r.blockerServo.setPosition(pos); break;
            case hoodServo: r.hoodServo.setPosition(pos); break;
            case turretServo1: r.turretServo1.setPosition(pos); break;
            case turretServo2: r.turretServo2.setPosition(pos); break;
            default: break;
        }

        telemetry.addData("Device", DEVICE);
        telemetry.addData("Power / Position", "%.2f / %.2f", POWER, pos);
        telemetry.update();
    }

    @Override
    public void stop() {
        r.leftFront.setPower(0);
        r.rightFront.setPower(0);
        r.leftBack.setPower(0);
        r.rightBack.setPower(0);
        r.intakeMotor.setPower(0);
        r.transferMotor.setPower(0);
        r.shooterMotor1.setPower(0);
        r.shooterMotor2.setPower(0);
    }
}