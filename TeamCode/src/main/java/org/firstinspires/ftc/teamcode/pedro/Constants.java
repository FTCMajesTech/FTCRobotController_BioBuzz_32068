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
        c.frontLeftName.set("FLdrive");
        c.frontRightName.set("FRdrive");
        c.backLeftName.set("BLdrive");
        c.backRightName.set("BRdrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("stalker");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.85677); //3.85677
        c.yPodOffset.set(-5.68786); //5.68786
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3168090911874433);
                Controller secondaryTranslationalForward = Controller.proportional(0.1170524938989362);
                Controller primaryTranslationalLateral = Controller.proportional(0.4241094400243139);
                Controller secondaryTranslationalLateral = Controller.proportional(0.15669710567603445);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012242528423272229));
                c.brake.set(Controller.proportionalFeedforward(0.010406149159781395));

                c.headingFeedback.set(Controller.proportional(4.3801264355971785));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05939533126247532, 0.003483368518285212));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08075524125123258, 0.06071823455001244));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016898235853134065, 0.0015336821991706602));

                c.maxAchievableForwardVelocity.set(82.85133984565292);
                c.maxAchievableStrafeVelocity.set(63.97170626885136);
                c.naturalForwardDeceleration.set(39.04312561745477);
                c.naturalStrafeDeceleration.set(77.30503300722768);

                c.maxPathSpeed.set(1.0);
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

