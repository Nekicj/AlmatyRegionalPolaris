package org.firstinspires.ftc.teamcode.robot.pedro;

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
        c.frontLeftName.set("lfd");
        c.frontRightName.set("rfd");
        c.backLeftName.set("lbd");
        c.backRightName.set("rbd");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-5.493352694774238);
        c.yPodOffset.set(-6.592127281849779);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3687589946149622);
                Controller secondaryTranslationalForward = Controller.proportional(0.13624659508841935);
                Controller primaryTranslationalLateral = Controller.proportional(0.532854056140151);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1968753356211785);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011614976842385053));
                c.brake.set(Controller.proportionalFeedforward(0.009872730316027294));

                c.headingFeedback.set(Controller.proportional(0.78));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0783449772197746, 0.002428046780462892));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09291183390966362, 0.11216460925631852));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001877187681626318, 0.0010052244621032568));

                c.maxAchievableForwardVelocity.set(83.19616077985465);
                c.maxAchievableStrafeVelocity.set(67.69583982727013);
                c.naturalForwardDeceleration.set(35.69714937979797);
                c.naturalStrafeDeceleration.set(71.32620943527967);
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