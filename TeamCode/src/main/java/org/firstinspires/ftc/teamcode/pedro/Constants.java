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
                Controller primaryTranslationalForward = Controller.proportional(0.32784813113869354);
                Controller secondaryTranslationalForward = Controller.proportional(0.12113112419234316);
                Controller primaryTranslationalLateral = Controller.proportional(0.5111997358795098);
                Controller secondaryTranslationalLateral = Controller.proportional(0.18887464289896544);


                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));


                c.coast.set(Controller.proportionalFeedforward(0.011495470362546023));
                c.brake.set(Controller.proportionalFeedforward(0.00977114980816412));


                c.headingFeedback.set(Controller.proportional(5.187491401491701));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0484444935921722, 0.006810160313113054));


                c.linearBrakeCoefficients.set(Matrix.diag(0.09524473723062381, 0.06654470666412349));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015942739899520786, 0.001581834166203485));


                c.maxAchievableForwardVelocity.set(77.3572851297182);
                c.maxAchievableStrafeVelocity.set(63.0661777239956);
                c.naturalForwardDeceleration.set(26.730295221576984);
                c.naturalStrafeDeceleration.set(65.96075789739353);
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

