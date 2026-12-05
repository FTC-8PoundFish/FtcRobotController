package org.firstinspires.ftc.teamcode.NewGen;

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
    // Not used anymore:
    // DriveTest / AutoShootFirst / AutoShootBASE use LauncherConfig instead
    public static int LAUNCHER_TARGET_VELOCITY = 1180; // 2678 RPM
    public static int LAUNCHER_MIN_VELOCITY = LAUNCHER_TARGET_VELOCITY - 20;

    public static MecanumConfig drivetrainConfig =
            new MecanumConfig(
                    c -> {
                        c.frontLeftName.set("leftFront");
                        c.frontRightName.set("rightFront");
                        c.backLeftName.set("leftBack");
                        c.backRightName.set("rightBack");
                        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
                        c.manualBrakeMode.set(true);
                    });

    public static PinpointConfig localizerConfig =
            new PinpointConfig(
                    c -> {
                        c.name.set("odo");
                        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                        c.xPodOffset.set(-0.11731330803998813);
                        c.yPodOffset.set(-6.725397185077817);
                        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                        c.globalDistanceUnit.set(DistanceUnit.INCH);
                        c.offsetUnits.set(DistanceUnit.INCH);
                    });

    public static ForesightConfig foresightConfig =
            new ForesightConfig(
                    c -> {
                        Controller primaryTranslationalForward =
                                Controller.proportional(0.20699618600426442);
                        Controller secondaryTranslationalForward =
                                Controller.proportional(0.07647955968861905);
                        Controller primaryTranslationalLateral =
                                Controller.proportional(0.264855055081655);
                        Controller secondaryTranslationalLateral =
                                Controller.proportional(0.09785686579525972);

                        c.forwardTranslational.set(
                                Controller.piecewise(secondaryTranslationalForward)
                                        .put(2.5, primaryTranslationalForward));
                        c.strafeTranslational.set(
                                Controller.piecewise(secondaryTranslationalLateral)
                                        .put(2.5, primaryTranslationalLateral));

                        c.coast.set(Controller.proportionalFeedforward(0.0164322119189628));
                        c.brake.set(Controller.proportionalFeedforward(0.01396738013111838));

                        c.headingFeedback.set(Controller.proportional(3.953570045662886));
                        c.headingBrakeCoefficients.set(
                                Vector2D.cartesian(0.05384108856082857, 0.0028469862600633993));

                        c.linearBrakeCoefficients.set(
                                Matrix.diag(0.013041456155967508, 0.03113367057030005));
                        c.quadraticBrakeCoefficients.set(
                                Matrix.diag(0.005678350515776478, 0.0027119677257293326));

                        c.maxAchievableForwardVelocity.set(45.93306423063002);
                        c.maxAchievableStrafeVelocity.set(38.415584228757616);
                        c.naturalForwardDeceleration.set(16.54447530457141);
                        c.naturalStrafeDeceleration.set(35.09808241223271);
                    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig));
    }
}
