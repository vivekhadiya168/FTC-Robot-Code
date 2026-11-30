
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Turret {

    private DcMotor turret;

    private static final double TURRET_POWER = 0.6;

    public Turret(HardwareMap hardwareMap) {

        turret = hardwareMap.get(DcMotor.class, "turret");

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setPower(0);
    }

    public void controlTurret(boolean dpadLeft, boolean dpadRight) {

        if (dpadLeft && !dpadRight) {
            turret.setPower(TURRET_POWER);
        }
        else if (dpadRight && !dpadLeft) {
            turret.setPower(-TURRET_POWER);
        }
        else {
            turret.setPower(0);
        }
    }

    public void stopTurret() {
        turret.setPower(0);
    }

    public double getPower() {
        return turret.getPower();
    }
}
