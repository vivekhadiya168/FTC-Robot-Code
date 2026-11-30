
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Turret_Encoder_Test")
public class Turret_Encoder_Test extends LinearOpMode {

    private DcMotor turret;

    @Override
    public void runOpMode() {

        turret = hardwareMap.get(DcMotor.class, "turret");

        turret.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        // Reset encoder
        turret.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        turret.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Turret Encoder Test Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double power = 0;

            if (gamepad1.dpad_right) {
                power = 0.2;
            }
            else if (gamepad1.dpad_left) {
                power = -0.2;
            }

            turret.setPower(power);

            int ticks = turret.getCurrentPosition();

            telemetry.addData("Encoder Ticks", ticks);
            telemetry.addData("Absolute Ticks", Math.abs(ticks));
            telemetry.addData("Motor Power", power);
            telemetry.addLine("Dpad Right = Rotate Right");
            telemetry.addLine("Dpad Left = Rotate Left");
            telemetry.update();
        }

        turret.setPower(0);
    }
}
