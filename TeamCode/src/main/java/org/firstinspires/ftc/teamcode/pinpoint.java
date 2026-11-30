
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class pinpoint {

    private GoBildaPinpointDriver pinpoint;

    public pinpoint(HardwareMap hardwareMap) {

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        // Use the correct 4-Bar pod
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        // Match Constants.java encoder directions
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        // Convert original Constants.java offsets from inches to mm
        pinpoint.setOffsets(
                -95.19369507,
                -83.38140106,
                DistanceUnit.MM
        );
    }

    public void reset() {
        pinpoint.resetPosAndIMU();
    }

    public void update() {
        pinpoint.update();
    }

    public double getX() {
        Pose2D position = pinpoint.getPosition();
        return position.getY(DistanceUnit.MM);
    }

    public double getY() {
        Pose2D position = pinpoint.getPosition();
        return position.getX(DistanceUnit.MM);
    }

    public double getHeading() {
        Pose2D position = pinpoint.getPosition();
        return -position.getHeading(AngleUnit.DEGREES);
    }
}
