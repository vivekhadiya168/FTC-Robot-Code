
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Stopper {

    private Servo stopper;

    public Stopper(HardwareMap hardwareMap) {

        // Initialize servo
        stopper = hardwareMap.get(Servo.class, "stopper");

        // Set original position
        stopper.setPosition(0.0);
    }

    public void controlStopper(boolean bButton, boolean xButton) {

        // B button: Move servo to 30 degrees
        if (bButton) {
            stopper.setPosition(0.5);
        }

        // X button: Return to original position
        else if (xButton) {
            stopper.setPosition(0.0);
        }
    }

    public void resetStopper() {
        stopper.setPosition(0.0);
    }

    public double getPosition() {
        return stopper.getPosition();
    }
}
