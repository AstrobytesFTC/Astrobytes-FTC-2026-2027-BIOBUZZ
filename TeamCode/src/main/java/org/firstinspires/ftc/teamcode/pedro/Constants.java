package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
         return null;
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.76949325545606);
        c.yPodOffset.set(-1.1389022690463495);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.36840700832374973);
                Controller secondaryTranslationalForward = Controller.proportional(0.13611654555906325);
                Controller primaryTranslationalLateral = Controller.proportional(0.5090738145467057);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1880891717721585);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.0201005165960003));
                c.brake.set(Controller.proportionalFeedforward(0.017085439106600254));

                c.headingFeedback.set(Controller.proportional(3.356294816997038));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07765969597644876, 0.0027702729614678635));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10368748869102107, 0.07464271570427389));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001017149939496257, 0.0014430316334056962));

                c.maxAchievableForwardVelocity.set(53.97693418234601);
                c.maxAchievableStrafeVelocity.set(41.398354284131685);
                c.naturalForwardDeceleration.set(30.018457252979456);
                c.naturalStrafeDeceleration.set(70.89919526707229);
            }
    );

}