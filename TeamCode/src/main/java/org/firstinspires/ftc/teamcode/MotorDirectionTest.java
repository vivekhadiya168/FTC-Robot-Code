
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "Motor_Direction_Test", group = "Test")
public class MotorDirectionTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        DcMotor fl = hardwareMap.get(DcMotor.class, "FL");
        DcMotor fr = hardwareMap.get(DcMotor.class, "FR");
        DcMotor bl = hardwareMap.get(DcMotor.class, "BL");
        DcMotor br = hardwareMap.get(DcMotor.class, "BR");

        // Same directions as your Constants.java
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotor[] motors = {fl, bl, fr, br};

        String[] names = {
                "Front Left",
                "Back Left",
                "Front Right",
                "Back Right"
        };

        telemetry.addLine("Motor Direction Test Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        for (int i = 0; i < motors.length && opModeIsActive(); i++) {

            telemetry.addData("Testing Motor", names[i]);
            telemetry.addLine("Motor will spin for 0.7 seconds");
            telemetry.update();

            motors[i].setPower(0.2);
            sleep(700);
            motors[i].setPower(0);

            sleep(1000);
        }

        for (DcMotor motor : motors) {
            motor.setPower(0);
        }

        telemetry.addLine("Motor Test Completed");
        telemetry.update();
    }
}
