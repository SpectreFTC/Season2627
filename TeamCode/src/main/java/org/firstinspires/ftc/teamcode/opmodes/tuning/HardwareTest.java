package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/**
 * - Pick up to 2 devices in FTC Dashboard > Configuration > HardwareTest.
 * - Motors: set POWER.   Servos: set POSITION.   NONE: nothing runs.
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

    public static Device DEVICE_1 = Device.NONE;
    public static double POWER_1 = 0;       // used when DEVICE_1 is a motor
    public static double POSITION_1 = 0.5;  // used when DEVICE_1 is a servo

    public static Device DEVICE_2 = Device.NONE;
    public static double POWER_2 = 0;       // used when DEVICE_2 is a motor
    public static double POSITION_2 = 0.5;  // used when DEVICE_2 is a servo

    private RobotHardware r;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        r = RobotHardware.getInstance(this);
    }

    @Override
    public void loop() {
        // Stop all motors first, then apply power to any selected motor
        r.leftFront.setPower(motorPower(Device.leftFront));
        r.rightFront.setPower(motorPower(Device.rightFront));
        r.leftBack.setPower(motorPower(Device.leftBack));
        r.rightBack.setPower(motorPower(Device.rightBack));
        r.intakeMotor.setPower(motorPower(Device.intakeMotor));
        r.transferMotor.setPower(motorPower(Device.transferMotor));
        r.shooterMotor1.setPower(motorPower(Device.shooterMotor1));
        r.shooterMotor2.setPower(motorPower(Device.shooterMotor2));

        double pos1 = Range.clip(POSITION_1, 0, 1);
        double pos2 = Range.clip(POSITION_2, 0, 1);

        applyServo(DEVICE_1, pos1);
        applyServo(DEVICE_2, pos2);

        telemetry.addData("Device 1", "%s | Pwr: %.2f | Pos: %.2f", DEVICE_1, POWER_1, pos1);
        telemetry.addData("Device 2", "%s | Pwr: %.2f | Pos: %.2f", DEVICE_2, POWER_2, pos2);
        telemetry.update();
    }

    private double motorPower(Device d) {
        if (DEVICE_1 == d) return POWER_1;
        if (DEVICE_2 == d) return POWER_2;
        return 0;
    }

    private void applyServo(Device d, double pos) {
        switch (d) {
            case flowerServo: r.flowerServo.setPosition(pos); break;
            case blockerServo: r.blockerServo.setPosition(pos); break;
            case hoodServo: r.hoodServo.setPosition(pos); break;
            case turretServo1: r.turretServo1.setPosition(pos); break;
            case turretServo2: r.turretServo2.setPosition(pos); break;
            default: break;
        }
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