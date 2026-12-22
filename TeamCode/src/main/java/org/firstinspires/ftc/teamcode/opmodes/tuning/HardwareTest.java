package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/**
 * - Type up to 2 device names in FTC Dashboard > Configuration > HardwareTest (not case sensitive).
 * - Motors: set POWER.   Servos: set POSITION.   NONE (or anything unrecognized): nothing runs.
 *
 * Motors: leftFront rightFront leftBack rightBack intakeMotor transferMotor shooterMotor1 shooterMotor2
 * Servos: flowerServo blockerServo hoodServo turretServo1 turretServo2
 */
@Config
@TeleOp(name = "Hardware Test", group = "Test")
public class HardwareTest extends OpMode {

    public static String DEVICE_1 = "NONE";
    public static double POWER_1 = 0;       // used when DEVICE_1 is a motor
    public static double POSITION_1 = 0.5;  // used when DEVICE_1 is a servo

    public static String DEVICE_2 = "NONE";
    public static double POWER_2 = 0;       // used when DEVICE_2 is a motor
    public static double POSITION_2 = 0.5;  // used when DEVICE_2 is a servo

    private static final String[] MOTORS = {
            "leftFront", "rightFront", "leftBack", "rightBack",
            "intakeMotor", "transferMotor", "shooterMotor1", "shooterMotor2"};
    private static final String[] SERVOS = {
            "flowerServo", "blockerServo", "hoodServo", "turretServo1", "turretServo2"};

    private RobotHardware r;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        r = RobotHardware.getInstance(this);
    }

    @Override
    public void loop() {
        // Every motor is set each loop: selected ones get their power, the rest get 0
        r.leftFront.setPower(motorPower("leftFront"));
        r.rightFront.setPower(motorPower("rightFront"));
        r.leftBack.setPower(motorPower("leftBack"));
        r.rightBack.setPower(motorPower("rightBack"));
        r.intakeMotor.setPower(motorPower("intakeMotor"));
        r.transferMotor.setPower(motorPower("transferMotor"));
        r.shooterMotor1.setPower(motorPower("shooterMotor1"));
        r.shooterMotor2.setPower(motorPower("shooterMotor2"));

        double pos1 = Range.clip(POSITION_1, 0, 1);
        double pos2 = Range.clip(POSITION_2, 0, 1);
        applyServo(DEVICE_1, pos1);
        applyServo(DEVICE_2, pos2);

        telemetry.addData("Device 1", "%s | Pwr: %.2f | Pos: %.2f%s", DEVICE_1, POWER_1, pos1, status(DEVICE_1));
        telemetry.addData("Device 2", "%s | Pwr: %.2f | Pos: %.2f%s", DEVICE_2, POWER_2, pos2, status(DEVICE_2));
        telemetry.update();
    }

    private static boolean is(String input, String name) {
        return input != null && input.trim().equalsIgnoreCase(name);
    }

    private static boolean inList(String input, String[] list) {
        for (String s : list) if (is(input, s)) return true;
        return false;
    }

    private static String status(String input) {
        if (is(input, "NONE") || inList(input, MOTORS) || inList(input, SERVOS)) return "";
        return "  <-- name not recognized";
    }

    private double motorPower(String name) {
        double p = 0;
        if (is(DEVICE_1, name)) p = POWER_1;
        if (is(DEVICE_2, name)) p = (is(DEVICE_1, name)) ? p : POWER_2; // device 1 wins if both pick the same motor
        return p;
    }

    private void applyServo(String d, double pos) {
        if (is(d, "flowerServo")) r.flowerServo.setPosition(pos);
        else if (is(d, "blockerServo")) r.blockerServo.setPosition(pos);
        else if (is(d, "hoodServo")) r.hoodServo.setPosition(pos);
        else if (is(d, "turretServo1")) r.turretServo1.setPosition(pos);
        else if (is(d, "turretServo2")) r.turretServo2.setPosition(pos);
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