package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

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

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.78313054439893);
        c.yPodOffset.set(-6.2030803407962);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.288423833261);
                Controller secondaryTranslationalForward = Controller.proportional(0.106564899563);
                Controller primaryTranslationalLateral = Controller.proportional(0.368847996853);
                Controller secondaryTranslationalLateral = Controller.proportional(0.136279479037);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011210643573));
                c.brake.set(Controller.proportionalFeedforward(0.009529047037));

                c.headingFeedback.set(Controller.proportional(1.816305061503));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.054129072371, 0.003528772579));

                c.linearBrakeCoefficients.set(Matrix.diag(0.111212080682, 0.078729104675));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.000993247775, 0.001481950290));

                c.maxAchievableForwardVelocity.set(82.686277694008);
                c.maxAchievableStrafeVelocity.set(68.278428311138);
                c.naturalForwardDeceleration.set(25.851056424744);
                c.naturalStrafeDeceleration.set(55.826247688227);
            }
    );
}