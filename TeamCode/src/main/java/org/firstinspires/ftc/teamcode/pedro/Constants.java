package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OTOSConfig;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new OTOSLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(false);
    });

    public static OTOSConfig localizerConfig = new OTOSConfig(c -> {
        c.name.set("optical_odometry");
        c.linearScalar.set(1.0339219875776395);
        c.angularScalar.set(0.9116733022282689);
        c.offset.set(new Pose(4.871999184916339, -1.778189591535433, Math.PI));
        c.linearUnit.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(85.0);
                Controller secondaryTranslationalForward = Controller.proportional(35.0);
                Controller primaryTranslationalLateral = Controller.proportional(70.0);
                Controller secondaryTranslationalLateral = Controller.proportional(30.0);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.46339280399952876));
                c.brake.set(Controller.proportionalFeedforward(0.45));

                c.headingFeedback.set(Controller.proportional(1.0));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.16970901489872264, -0.03322872172671155));

                c.linearBrakeCoefficients.set(Matrix.diag(0.075, 0.22));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0023903946187183887, 0.0019807630725594914));

                c.maxAchievableForwardVelocity.set(59.8705743713425);
                c.maxAchievableStrafeVelocity.set(52.43486463692278);
                c.naturalForwardDeceleration.set(40.0);
                c.naturalStrafeDeceleration.set(75.0);
            }
    );
}