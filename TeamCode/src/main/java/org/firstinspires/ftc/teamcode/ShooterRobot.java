
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Shooter")
public class ShooterRobot extends LinearOpMode {

    private Intake intake;
    private Shooter shooter;

    @Override
    public void runOpMode() {

        // Initialize intake motor
        intake = new Intake(hardwareMap);

        // Initialize shooter motors
        shooter = new Shooter(hardwareMap);

        telemetry.addLine("Shooter Ready");
        telemetry.update();

        // Wait for START
        waitForStart();

        try {
            while (opModeIsActive()) {

                // INTAKE CONTROL

                // Left bumper: Intake reverse
                // Left trigger: Intake forward
                // Release controls: Stop intake

                intake.controlIntake(
                        gamepad1.left_bumper,
                        gamepad1.left_trigger
                );

                // SHOOTER CONTROL

                // Right bumper: SR reverse, SL forward
                // Release right bumper: Stop both motors

                shooter.controlShooter(
                        gamepad1.right_bumper
                );

                // TELEMETRY

                telemetry.addLine("Intake Controls");

                telemetry.addData("Intake Reverse",
                        gamepad1.left_bumper);

                telemetry.addData("Intake Forward",
                        gamepad1.left_trigger > 0.1);

                telemetry.addLine("Shooter Controls");

                telemetry.addData("Shooter Active",
                        gamepad1.right_bumper);

                telemetry.update();
            }
        }
        finally {

            // Stop all motors when OpMode ends
            intake.stopIntake();
            shooter.stopShooter();
        }
    }
}
