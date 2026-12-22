package org.firstinspires.ftc.teamcode.opmodes.Auto;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.blockerWaitTime;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class RedOneTip extends OpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.3327, 8.6376, 180);
    private final Pose path1 = poseFactory.of(8.169, 8.4609, 180);
    private final Pose path1Control1 = poseFactory.of(36.1481, 7.8475, 0);
    private final Pose point2 = poseFactory.of(22.6672, 8.4706, 180);
    private final Pose point3 = poseFactory.of(9.6224, 8.2829, 180);
    private final Pose point4 = poseFactory.of(54.3667, 22.2441, 180);
    private final Pose point4Control1 = poseFactory.of(25.8721, 19.52, 0);
    private final Pose point5 = poseFactory.of(13.4494, 65.9624, -90);
    private final Pose point5Control1 = poseFactory.of(27.8729, 23.338, 0);
    private final Pose point5Control2 = poseFactory.of(13.3359, 48.9236, 0);
    private final Pose point6 = poseFactory.of(9.28, 98.8382, -90);
    private final Pose point6Control1 = poseFactory.of(9.4266, 66.2498, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).constant(point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5Control2, point5).constant(point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).constant(point6);
    }
    Follower f;
    CommandScheduler c;
    ShooterSubsystem shooterSubsystem;
    @Override
    public void init() {
        RobotHardware r = RobotHardware.getInstance(this);
        shooterSubsystem = new ShooterSubsystem(r, "BLUE");
        IntakeSubsystem intake = new IntakeSubsystem(r);
        f = Constants.create(hardwareMap);
        f.setPose(start);
        c = CommandScheduler.getInstance();
        c.reset();
        c.schedule(
                new SequentialCommandGroup(
                        new InstantCommand(()->shooterSubsystem.setTargetTurretAngle(-90)),
                        new InstantCommand(()->shooterSubsystem.setTargetVelocity(10600)),
                        new InstantCommand(()->shooterSubsystem.setHoodAngle(17)),
                        new WaitCommand(1500),
                        new InstantCommand(intake::shoot),
                        new WaitCommand(3000),
                        new InstantCommand(intake::intake),
                        new FollowPathCommand(f, path1(), 0.4).withTimeout(4000),
                        new FollowPathCommand(f, path2(), true, 0.8),
                        new FollowPathCommand(f, path3(), 0.4).withTimeout(4000),
                        new FollowPathCommand(f, path4()),
                        new InstantCommand(()->shooterSubsystem.setTargetVelocity(10100)),
                        new InstantCommand(()->shooterSubsystem.setHoodAngle(15)),
                        new InstantCommand(intake::shoot),
                        new WaitCommand(3000),
                        new FollowPathCommand(f, path5()),
                        new FollowPathCommand(f, path6(), true, 0.6)
                )
        );
    }

    @Override
    public void loop() {
        shooterSubsystem.update();
        c.run();
        f.update();
    }
}
