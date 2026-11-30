
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    private DcMotor intake;

    public Intake(HardwareMap hardwareMap) {

        intake = hardwareMap.get(DcMotor.class, "intake");

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
    }

    public void controlIntake(boolean leftBumper, double leftTrigger) {

        if (leftBumper) {
            intake.setPower(0.6);
        }
        else if (leftTrigger > 0.1) {
            intake.setPower(-0.6);
        }
        else {
            intake.setPower(0);
        }
    }

    public void stopIntake() {
        intake.setPower(0);
    }
}
