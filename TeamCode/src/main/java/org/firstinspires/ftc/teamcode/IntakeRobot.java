
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Intake")
public class IntakeRobot extends LinearOpMode {

    private Intake intake;

    @Override
    public void runOpMode() {

        // Initialize intake motor using Intake class
        intake = new Intake(hardwareMap);

        telemetry.addLine("Intake Ready");
        telemetry.update();

        // Wait for driver to press START
        waitForStart();

        try {
            while (opModeIsActive()) {

                // INTAKE CONTROL

                // Left bumper: Reverse intake at 0.7 power
                // Left trigger: Forward intake at 0.7 power
                // Release controls: Stop intake

                intake.controlIntake(
                        gamepad1.left_bumper,
                        gamepad1.left_trigger
                );

                // TELEMETRY

                telemetry.addLine("Intake Controls");

                telemetry.addData("Intake Reverse",
                        gamepad1.left_bumper);

                telemetry.addData("Intake Forward",
                        gamepad1.left_trigger > 0.1);

                telemetry.update();
            }
        }
        finally {

            // Stop intake motor when OpMode ends
            intake.stopIntake();
        }
    }
}
