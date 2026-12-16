package org.firstinspires.ftc.teamcode.opmodes.TeleOp;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.globals.BulkCache;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class BlueTeleop extends OpMode {
    private MainTeleop tele;
    @Override
    public void init() {
        RobotHardware r = RobotHardware.getInstance(this);
        BulkCache bulkCache = new BulkCache(hardwareMap);
        Follower follower = Constants.create(hardwareMap);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        tele = new MainTeleop(r, gamepad1, gamepad2, follower, bulkCache, scheduler, true);
        tele.init();
    }

    @Override
    public void loop() {
        tele.loop();
    }
}
