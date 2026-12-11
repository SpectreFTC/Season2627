package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("em3");
        c.frontRightName.set("cm2");
        c.backLeftName.set("em0");
        c.backRightName.set("cm3");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("ei0");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.44569054551012);
        c.yPodOffset.set(-5.787212942528912);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3033806285122981);
                Controller secondaryTranslationalForward = Controller.proportional(0.11209103575560113);
                Controller primaryTranslationalLateral = Controller.proportional(0.523062542433365);
                Controller secondaryTranslationalLateral = Controller.proportional(0.19325763294058584);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01380700337870682));
                c.brake.set(Controller.proportionalFeedforward(0.011735952871900796));

                c.headingFeedback.set(Controller.proportional(5.20613780603205));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0581615571540809, 0.0028295110269182817));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10778910979501971, 0.05760880270324685));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010025230812138904, 0.0016493577779932893));

                c.maxAchievableForwardVelocity.set(73.18560559089286);
                c.maxAchievableStrafeVelocity.set(58.40146580502511);
                c.naturalForwardDeceleration.set(32.42789909049925);
                c.naturalStrafeDeceleration.set(64.7959421833816);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}