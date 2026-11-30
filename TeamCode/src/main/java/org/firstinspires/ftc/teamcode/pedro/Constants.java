
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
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

    // Mecanum drivetrain configuration
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {

        c.frontLeftName.set("FL");
        c.frontRightName.set("FR");
        c.backLeftName.set("BL");
        c.backRightName.set("BR");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // Pinpoint configuration from mentor's code
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.7958043015847998);
        c.yPodOffset.set(-3.5497863649383303);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight configuration from mentor's code
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {

        // End and deviation settings
        c.brakeAtEnd.set(true);
        c.translationalDeviationTolerance.set(2.0);
        c.headingDeviationTolerance.set(Math.toRadians(5));

        // Forward controllers
        Controller primaryTranslationalForward =
                Controller.proportional(0.3);

        Controller secondaryTranslationalForward =
                Controller.proportional(0.1);

        // Lateral controllers
        Controller primaryTranslationalLateral =
                Controller.proportional(0.3);

        Controller secondaryTranslationalLateral =
                Controller.proportional(0.1);

        c.forwardTranslational.set(
                Controller.piecewise(secondaryTranslationalForward)
                        .put(2.5, primaryTranslationalForward)
        );

        c.strafeTranslational.set(
                Controller.piecewise(secondaryTranslationalLateral)
                        .put(2.5, primaryTranslationalLateral)
        );

        // Feedforward
        c.coast.set(
                Controller.proportionalFeedforward(0.010978350889324107)
        );

        c.brake.set(
                Controller.proportionalFeedforward(0.008731598255925491)
        );

        // Heading control
        c.headingFeedback.set(
                Controller.proportional(5.258721785960744)
        );

        c.headingBrakeCoefficients.set(
                Vector2D.cartesian(
                        0.05642143125655298,
                        0.0063829525363003695
                )
        );

        // Braking coefficients
        c.linearBrakeCoefficients.set(
                Matrix.diag(
                        0.10605894992901523,
                        0.08719146175596092
                )
        );

        c.quadraticBrakeCoefficients.set(
                Matrix.diag(
                        0.0014663966976606565,
                        0.0013837064502458813
                )
        );

        // Velocity and deceleration
        c.maxAchievableForwardVelocity.set(72.72923108818539);
        c.maxAchievableStrafeVelocity.set(52.34323936525474);

        c.naturalForwardDeceleration.set(50.01144677379789);
        c.naturalStrafeDeceleration.set(104.49787535782846);

        c.maxVelocityConstraint.set(50.0);
    });

    // Create complete Pedro follower
    public static Follower create(HardwareMap h) {

        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    // Create drivetrain separately
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {

        return new Mecanum(
                hardwareMap,
                drivetrainConfig
        );
    }

    // Create Pinpoint localizer separately
    public static PinpointLocalizer createLocalizer(HardwareMap hardwareMap) {

        return new PinpointLocalizer(
                hardwareMap,
                localizerConfig
        );
    }
}
