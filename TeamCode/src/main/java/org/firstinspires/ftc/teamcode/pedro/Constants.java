package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });
    public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {
        c.leftEncoderName.set("lf");
        c.rightEncoderName.set("rf");
        c.strafeEncoderName.set("lr");
        c.leftPodY.set(4.259896620192799);
        c.rightPodY.set(-4.291178798397208);
        c.strafePodX.set(-5.7675435770305254);
        c.forwardTicksToInches.set(0.0019269776712814515);
        c.strafeTicksToInches.set(0.0019191555715485187);
        c.turnTicksToRadians.set(0.0017766605413402185);
        c.leftEncoderDirection.set(Encoder.FORWARD);
        c.rightEncoderDirection.set(Encoder.REVERSE);
        c.strafeEncoderDirection.set(Encoder.FORWARD);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward =
                        Controller.proportional(0.4991472154296492);
                Controller secondaryTranslationalForward =
                        Controller.proportional(0.12442155864201956);
                Controller primaryTranslationalLateral =
                        Controller.proportional(0.7419235154717212);
                Controller secondaryTranslationalLateral =
                        Controller.proportional(0.2041209144053534);

                c.forwardTranslational.set(
                        Controller.piecewise(secondaryTranslationalForward)
                                .put(2.5, primaryTranslationalForward)
                );
                c.strafeTranslational.set(
                        Controller.piecewise(secondaryTranslationalLateral)
                                .put(2.5, primaryTranslationalLateral)
                );

                c.coast.set(
                        Controller.proportionalFeedforward(0.012482518366826581)
                );
                c.brake.set(
                        Controller.proportionalFeedforward(0.010610140611802594)
                );

                c.headingFeedback.set(
                        Controller.proportional(4.658135836286645)
                );
                c.headingBrakeCoefficients.set(
                        Vector2D.cartesian(
                                0.04428739579976299,
                                0.004872757915349072
                        )
                );

                c.linearBrakeCoefficients.set(
                        Matrix.diag(
                                0.059532511793155,
                                0.04571335967811397
                        )
                );
                c.quadraticBrakeCoefficients.set(
                        Matrix.diag(
                                0.0014628592372120848,
                                0.0016866408644389142
                        )
                );

                c.maxAchievableForwardVelocity.set(83.0536179871656);
                c.maxAchievableStrafeVelocity.set(67.13747845376643);
                c.naturalForwardDeceleration.set(38.80214428365482);
                c.naturalStrafeDeceleration.set(88.25768359454763);
            }
    );

}