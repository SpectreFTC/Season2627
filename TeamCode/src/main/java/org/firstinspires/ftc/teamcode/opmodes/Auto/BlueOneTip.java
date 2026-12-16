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
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class BlueOneTip extends OpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(85.6673, 132.3624, -90);
    private final Pose path1 = poseFactory.of(132.831, 132.5391, 0);
    private final Pose path1Control1 = poseFactory.of(104.8519, 133.1525, 0);
    private final Pose point2 = poseFactory.of(118.3328, 132.5294, 0);
    private final Pose point3 = poseFactory.of(131.3776, 132.7171, 0);
    private final Pose point4 = poseFactory.of(86.6333, 118.7559, 0);
    private final Pose point4Control1 = poseFactory.of(115.1279, 121.48, 0);
    private final Pose point5 = poseFactory.of(127.5506, 75.0376, 90);
    private final Pose point5Control1 = poseFactory.of(113.1271, 117.662, 0);
    private final Pose point5Control2 = poseFactory.of(127.6641, 92.0764, 0);
    private final Pose point6 = poseFactory.of(131.72, 42.1618, 90);
    private final Pose point6Control1 = poseFactory.of(131.5734, 74.7502, 0);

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
                shooterSubsystem.runShooter(f::pose),
                new SequentialCommandGroup(
                        new InstantCommand(()->shooterSubsystem.setTargetVelocity(10200)),
                        new InstantCommand(()->shooterSubsystem.setHoodAngle(17)),
                        new WaitCommand(1000),
                        new InstantCommand(intake::shoot),
                        new WaitCommand(3000),
                        new InstantCommand(intake::intake),
                        new FollowPathCommand(f, Paths.path(path1(), path2(), path3(), path4())),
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
