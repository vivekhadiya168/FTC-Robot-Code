
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Hudder {

    private Servo hudder;

    public Hudder(HardwareMap hardwareMap) {

        // Initialize servo
        hudder = hardwareMap.get(Servo.class, "hudder");

        // Set original position
        hudder.setPosition(1.0);
    }

    public void controlHudder(boolean yButton, boolean aButton) {

        // Y button: Move servo to position 0.5
        if (yButton) {
            hudder.setPosition(0.5);
        }

        // A button: Return to original position
        else if (aButton) {
            hudder.setPosition(1.0);
        }
    }

    public void resetHudder() {
        hudder.setPosition(1.0);
    }

    public double getPosition() {
        return hudder.getPosition();
    }
}
