package org.firstinspires.ftc.teamcode.opmodes.TeleOp;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.autoPose;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.blockerWaitTime;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.gamepad.TriggerReader;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.globals.BulkCache;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;

public class MainTeleop {
    private enum IntakeMode { IDLE, INTAKE, EJECT, SHOOT, ABOUT_TO_SHOOT, JUST_SHOT }
    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private final Follower follower;
    private final BulkCache bulk;
    private final String ALLIANCE;
    private final CommandScheduler scheduler;
    private final GamepadEx gamepadEx;
    private final Gamepad gamepad2;
//    private final TriggerReader rightTrigger;
    private IntakeMode intakeMode = IntakeMode.IDLE;
    private boolean flowerToggle;

    public MainTeleop(RobotHardware robotHardware, Gamepad gamepad1, Gamepad gamepad2, Follower follower, BulkCache bulk, CommandScheduler scheduler, boolean isBlue){
        if(isBlue) ALLIANCE = "BLUE";
        else ALLIANCE = "RED";
        this.shooter = new ShooterSubsystem(robotHardware, ALLIANCE);
        this.intake = new IntakeSubsystem(robotHardware);
        this.follower = follower;
        this.bulk = bulk;
        this.scheduler = scheduler;
        gamepadEx = new GamepadEx(gamepad1);
//        rightTrigger = new TriggerReader(gamepadEx, GamepadKeys.Trigger.RIGHT_TRIGGER);
        this.gamepad2 = gamepad2;
    }
    public void init(){
        shooter.init();
        follower.setPose(autoPose);
        intake.init();
        bindIntakeControls();
    }
    double velo = 10100;
    double angle = 15;
    public void loop() {
        bulk.clearCache();
        shooter.setTargetVelocity(velo);
        shooter.setHoodAngle(angle);
        shooter.aimAt(follower.pose());
        intakeMode = readIntakeMode();
        scheduler.run();
        if(gamepad2.dpad_down){
            ManualDrive.driveOrHold(follower, gamepadEx.getLeftY(), -gamepadEx.getLeftX(), -gamepadEx.getRightX());
        }else{
            follower.manual(gamepadEx.getLeftY(), -gamepadEx.getLeftX(), -gamepadEx.getRightX());
        }

        shooter.update();
        follower.update();
        if(gamepadEx.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
            flowerToggle = !flowerToggle;
        }
        if(flowerToggle) {
            intake.flowerIntakeRampDown();
        }
        else {
            intake.flowerIntakeRampUp();
        }
        if(gamepad2.xWasPressed())
            follower.setPose(new Pose(7.90265, 7.25, Math.toRadians(90)));
        if(gamepad2.yWasPressed())
            follower.setPose(new Pose(7.90265, 141.5-7.25, Math.toRadians(270)));
        if(gamepad2.aWasPressed())
            follower.setPose(new Pose(141.5-7.90265, 7.25, Math.toRadians(90)));
        if(gamepad2.bWasPressed())
            follower.setPose(new Pose(141.5-7.90265, 141.5-7.25, Math.toRadians(270)));
        gamepadEx.readButtons();
        //close
        if(gamepad2.right_bumper){
            velo = 10000;
            angle = 10;
        }
        //mid
        if(gamepad2.left_bumper){
            velo = 10100;
            angle = 15;
        }
        //far
        if(gamepad2.dpad_up){
            velo = 10200;
            angle = 17;
        }

    }

    /**
     * The whole intake "state controller". Priority is the order of the ifs: first match wins.
     */
    private IntakeMode readIntakeMode() {
        boolean ejectHeld  = gamepadEx.isDown(GamepadKeys.Button.LEFT_BUMPER);
//        boolean shootJustPressed = rightTrigger.wasJustPressed();
        boolean shootHeld  = gamepadEx.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0;
//        boolean shootJustReleased = rightTrigger.wasJustReleased();
        boolean intakeHeld = gamepadEx.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0;

        if (ejectHeld) return IntakeMode.EJECT;
//        if (shootJustPressed) return IntakeMode.ABOUT_TO_SHOOT;
        if (shootHeld) return IntakeMode.SHOOT;
//        if (shootJustReleased) return IntakeMode.JUST_SHOT;
        if (intakeHeld) return IntakeMode.INTAKE;
        return IntakeMode.IDLE;
    }

    private Trigger whenIntakeModeIs(IntakeMode mode) {
        return new Trigger(() -> intakeMode == mode);
    }

    private void bindIntakeControls() {
        // Runs whenever no other intake command is active (nothing held).
        intake.setDefaultCommand(new RunCommand(()->intake.setPower(0,0), intake));

        // whileActiveOnce: start when the mode is entered, cancel when it's left.
        // Every command requires `intake`, so starting one interrupts whichever was running.
        whenIntakeModeIs(IntakeMode.INTAKE).whileActiveOnce(
                new RunCommand(intake::intake, intake)
        );

        whenIntakeModeIs(IntakeMode.EJECT).whileActiveOnce(
                new RunCommand(intake::eject, intake)
        );
        whenIntakeModeIs(IntakeMode.ABOUT_TO_SHOOT).whileActiveOnce(
                new SequentialCommandGroup(
                        new InstantCommand(intake::allowToShoot),
                        new WaitCommand(blockerWaitTime)
                )
        );
        whenIntakeModeIs(IntakeMode.SHOOT).whileActiveOnce(
                new RunCommand(intake::shoot, intake)
        );
//        whenIntakeModeIs(IntakeMode.ABOUT_TO_SHOOT).whileActiveOnce(
//                new SequentialCommandGroup(
//                        new InstantCommand(intake::allowToShoot),
//                        new WaitCommand(blockerWaitTime)
//                )
//        );
//        whenIntakeModeIs(IntakeMode.JUST_SHOT).whileActiveOnce(
//                new SequentialCommandGroup(
//                        new InstantCommand(intake::denyShoot),
//                        new WaitCommand(blockerWaitTime)
//                )
//        );
    }
}
