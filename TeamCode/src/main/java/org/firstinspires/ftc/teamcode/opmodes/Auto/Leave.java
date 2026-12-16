package org.firstinspires.ftc.teamcode.opmodes.Auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class Leave extends OpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(0, 0, 0);
    private final Pose path1 = poseFactory.of(0, 10, 0);

    public Path path1() {
        return Paths.line(start, path1).tangent();
    }

    Follower f;
    CommandScheduler c;
    @Override
    public void init() {
        f = Constants.create(hardwareMap);
        f.setPose(start);
        c = CommandScheduler.getInstance();
        c.reset();
        c.schedule(
                new SequentialCommandGroup(

                        new FollowPathCommand(f, path1())
                )
        );
    }

    @Override
    public void loop() {
        c.run();
        f.update();
    }
}
