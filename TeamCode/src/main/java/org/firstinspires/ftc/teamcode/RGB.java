
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RGB {

    private Servo rgb;

    // Replace these with your RGB device's color positions
    private static final double OFF = 0.0;
    private static final double RED = 0.277;
    private static final double GREEN = 0.500;

    public RGB(HardwareMap hardwareMap) {

        rgb = hardwareMap.get(Servo.class, "rgb");

        turnOff();
    }

    public void turnOff() {
        rgb.setPosition(OFF);
    }

    public void setAccelerating() {
        rgb.setPosition(RED);
    }

    public void setReady() {
        rgb.setPosition(GREEN);
    }

    public double getPosition() {
        return rgb.getPosition();
    }
}
