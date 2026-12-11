package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;
import static org.firstinspires.ftc.teamcode.globals.RobotUtils.normalizeAngleInDegrees;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.geometry.Vector2d;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;
import org.firstinspires.ftc.teamcode.globals.ServoEx;
import org.firstinspires.ftc.teamcode.globals.TagPoses;

import java.util.function.Supplier;

public class ShooterSubsystem implements Subsystem{
    private final DcMotorEx shooterMotor1, shooterMotor2AndTEncoder;
    private final VoltageSensor voltageSensor;
    private final CRServo turretServo1, turretServo2;
    private final ServoEx hoodServo;
    private final PIDFController shooterPowerController = new PIDFController(SHOOTER_kP, SHOOTER_kI, SHOOTER_kD, 0);
    private final PIDFController turretPowerController = new PIDFController(TURRET_kP, TURRET_kI, TURRET_kD, 0);
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double lastVelocity, lastTurretAngle, turretOffset, voltage = NOMINAL_VOLTAGE;
    private double targetVelocity, targetTurretAngle;
    private String ALLIANCE;
    private Command runCommand;
    //(distance, velocity)
    private final InterpLUT shooterDistanceToVelo = new InterpLUT()
            .add(1, 2)
            .add(2, 3)
            .add(3, 4)
            .add(4,5)
            .add(5, 6)
            .add(6, 7)
            .createLUT();
    //(distance, angle)
    private final InterpLUT shooterDistanceToHoodAngle = new InterpLUT()
            .add(1, 2)
            .add(2, 3)
            .add(3, 4)
            .add(4,5)
            .add(5, 6)
            .add(6, 7)
            .createLUT();

    public ShooterSubsystem(RobotHardware robot, String ALLIANCE){
        this.shooterMotor1 = robot.shooterMotor1;
        this.shooterMotor2AndTEncoder = robot.shooterMotor2;
        this.voltageSensor = robot.voltageSensor;
        this.turretServo1 = robot.turretServo1;
        this.turretServo2 = robot.turretServo2;
        this.hoodServo = new ServoEx(robot.hoodServo,
                hoodServoRange, hoodServoPositionAtCalibration, hoodServoAngleAtCalibration,
                false);
        this.ALLIANCE = ALLIANCE;
    }
    private double distance;

    public Command runShooter(Supplier<Pose> rPoseSupplier){
        runCommand = new RunCommand(() -> {
            aimAt(rPoseSupplier.get());
            targetVelocity = shooterDistanceToVelo.get(distance);
            setHoodAngle(shooterDistanceToHoodAngle.get(distance));
        });
        return runCommand;
    }

    public void aimAt(Pose rPose){
        Pose2d tagPose = rPose.y() > 70.75 ? TagPoses.get(ALLIANCE + " SCORING") : TagPoses.get(ALLIANCE + " AUDIENCE");
        double h = rPose.heading();
        double turretX = rPose.x() + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h);
        double turretY = rPose.y() + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);
        Vector2d toGoal = new Vector2d(tagPose).minus(new Vector2d(turretX, turretY));
        distance = toGoal.magnitude();
        targetTurretAngle = pickTurretAngle(Math.toDegrees(toGoal.angle() - h));
    }
    public Command stopShooter(){
        return new InstantCommand(() -> {
            if (runCommand != null) runCommand.cancel();
            targetVelocity = 0;
        });
    }
    public boolean isReady(){
        return targetVelocity != 0
                && Math.abs(targetVelocity - lastVelocity) < SHOOTER_VELOCITY_TOLERANCE
                && Math.abs(targetTurretAngle - lastTurretAngle) < TURRET_ANGLE_TOLERANCE;
    }
    public void setTargetVelocity(double velocity){ targetVelocity = velocity; }
    public void setTargetTurretAngle(double angle){ targetTurretAngle = Range.clip(angle, TURRET_MIN_ANGLE, TURRET_MAX_ANGLE); }
    public double getVelocity(){ return lastVelocity; }
    public double getTurretAngle(){ return lastTurretAngle; }
    public double getTargetTurretAngle(){ return targetTurretAngle; }
    public double getDistance(){ return distance; }
    private void setTurretAngle(double targetTurretAngle){
        double error = targetTurretAngle - lastTurretAngle;
        double power = turretPowerController.calculate(-error, 0) + Math.signum(error) * TURRET_KS;
        if (Math.abs(error) < TURRET_ANGLE_TOLERANCE) power = 0;
        power = Range.clip(power, -1, 1);
        turretServo1.setPower(power);
        turretServo2.setPower(power);
    }
    private double pickTurretAngle(double angle){
        // same direction, but the version closest to where the turret is already aiming
        double target = targetTurretAngle + normalizeAngleInDegrees(angle - targetTurretAngle);
        // past a limit: unwind a full turn the other way, if that's still inside the limits
        if (target > TURRET_MAX_ANGLE && target - 360 >= TURRET_MIN_ANGLE) target -= 360;
        else if (target < TURRET_MIN_ANGLE && target + 360 <= TURRET_MAX_ANGLE) target += 360;
        // if the limits cover less than a full turn, some angles can't be reached: stop at the limit
        return Range.clip(target, TURRET_MIN_ANGLE, TURRET_MAX_ANGLE);
    }
    public void setHoodAngle(double angle){
        hoodServo.setAngle(angle);
    }
    private void setVelocity(double targetVelocity){
        if (targetVelocity == 0) {
            shooterPowerController.reset();
            setPower(0);
            return;
        }
        double setPower = kV * targetVelocity + kS * Math.signum(targetVelocity);
        setPower += shooterPowerController.calculate(lastVelocity, targetVelocity);
        setPower(setPower);
    }
    private void setPower(double power){
        power = Range.clip(power * NOMINAL_VOLTAGE / voltage, -1, 1);
        shooterMotor1.setPower(power);
        shooterMotor2AndTEncoder.setPower(power);
    }
    private void readVoltage(){
        double reading = voltageSensor.getVoltage();
        if (reading > 6) voltage = reading; // ignore bad zero readings
        voltageTimer.reset();
    }


    @Override
    public void init() {
        readVoltage();
        shooterMotor2AndTEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor2AndTEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretOffset = turretRawOldPos;
        lastTurretAngle = targetTurretAngle = turretOffset / TICKS_IN_A_REV * 360;
    }


    @Override
    public void update() {
        lastVelocity = shooterMotor1.getVelocity();
        double lastTPos = shooterMotor2AndTEncoder.getCurrentPosition() + turretOffset;
        turretRawOldPos = lastTPos;
        lastTurretAngle = lastTPos / TICKS_IN_A_REV * 360;
        if (voltageTimer.milliseconds() > 500) readVoltage();

        setVelocity(targetVelocity);
        setTurretAngle(targetTurretAngle);
    }
}