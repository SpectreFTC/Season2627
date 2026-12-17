package org.firstinspires.ftc.teamcode.opmodes.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/**
 * Type a device name into DEVICE in FTC Dashboard > Configuration > HardwareTest (no dropdown).
 *   Motors: set POWER.   Servos: set POSITION.   NONE (or anything unrecognized): nothing runs.
 *
 * Motors: leftFront rightFront leftBack rightBack intakeMotor transferMotor shooterMotor1 shooterMotor2
 * Servos: flowerServo blockerServo hoodServo turretServo1 turretServo2
 * (not case sensitive)
 */
@Config
@TeleOp(name = "Hardware Test", group = "Test")
public class HardwareTest extends OpMode {

    public static String DEVICE = "NONE";
    public static double POWER = 0;      // used when a motor is selected
    public static double POSITION = 0.5; // used when a servo is selected

    private RobotHardware r;

    private boolean is(String name) {
        return DEVICE != null && DEVICE.trim().equalsIgnoreCase(name);
    }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        r = RobotHardware.getInstance(this);
    }

    @Override
    public void loop() {
        // Motors: only the selected one gets POWER, all others are 0
        r.leftFront.setPower(is("leftFront") ? POWER : 0);
        r.rightFront.setPower(is("rightFront") ? POWER : 0);
        r.leftBack.setPower(is("leftBack") ? POWER : 0);
        r.rightBack.setPower(is("rightBack") ? POWER : 0);
        r.intakeMotor.setPower(is("intakeMotor") ? POWER : 0);
        r.transferMotor.setPower(is("transferMotor") ? POWER : 0);
        r.shooterMotor1.setPower(is("shooterMotor1") ? POWER : 0);
        r.shooterMotor2.setPower(is("shooterMotor2") ? POWER : 0);

        // Servos: only the selected one is sent POSITION (the others hold their last position)
        double pos = Range.clip(POSITION, 0, 1);
        boolean recognized = !is("NONE") && (
                is("leftFront") || is("rightFront") || is("leftBack") || is("rightBack")
                        || is("intakeMotor") || is("transferMotor") || is("shooterMotor1") || is("shooterMotor2"));
        if (is("flowerServo")) { r.flowerServo.setPosition(pos); recognized = true; }
        else if (is("blockerServo")) { r.blockerServo.setPosition(pos); recognized = true; }
        else if (is("hoodServo")) { r.hoodServo.setPosition(pos); recognized = true; }
        else if (is("turretServo1")) { r.turretServo1.setPosition(pos); recognized = true; }
        else if (is("turretServo2")) { r.turretServo2.setPosition(pos); recognized = true; }
        telemetry.addLine("Servos: flowerServo, blockerServo, hoodServo, turretServo1, turretServo2");
        telemetry.addLine("Motors: leftFront, rightFront, leftBack, rightBack, intakeMotor, transferMotor, shooterMotor1, shooterMotor2");

        telemetry.addData("Device", DEVICE + (recognized ? "" : "  (nothing selected / name not recognized)"));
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