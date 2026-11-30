
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "SR_Velocity_Test")
public class SRVelocityTest extends LinearOpMode {

    private DcMotorEx sr;

    private static final double TARGET_VELOCITY = -1200;
    private static final double VELOCITY_TOLERANCE = 50;

    @Override
    public void runOpMode() {

        // ==============================
        // INITIALIZE SR MOTOR
        // ==============================

        sr = hardwareMap.get(DcMotorEx.class, "SR");

        sr.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        sr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ==============================
        // SET PIDF
        // ==============================

        PIDFCoefficients srPIDF =
                new PIDFCoefficients(18, 0.09, 0, 12);

        sr.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                srPIDF
        );

        sr.setVelocity(0);

        telemetry.addLine("SR Motor Ready");
        telemetry.addLine("Hold Right Bumper to Run -1200");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {

                // ==============================
                // SR VELOCITY CONTROL
                // ==============================

                boolean shooterActive = gamepad1.right_bumper;

                double target = shooterActive
                        ? TARGET_VELOCITY : 0;

                sr.setVelocity(target);

                // ==============================
                // READ ACTUAL VELOCITY
                // ==============================

                double actualVelocity = sr.getVelocity();

                double velocityError = target - actualVelocity;

                boolean ready =
                        shooterActive
                                && Math.abs(velocityError)
                                <= VELOCITY_TOLERANCE;

                // ==============================
                // TELEMETRY
                // ==============================

                telemetry.addLine("SR Negative Velocity Test");

                telemetry.addData(
                        "Shooter Active",
                        shooterActive
                );

                telemetry.addData(
                        "Target Velocity",
                        "%.1f ticks/sec",
                        target
                );

                telemetry.addData(
                        "Actual Velocity",
                        "%.1f ticks/sec",
                        actualVelocity
                );

                telemetry.addData(
                        "Velocity Error",
                        "%.1f ticks/sec",
                        velocityError
                );

                telemetry.addData(
                        "Target Reached",
                        ready ? "YES" : "NO"
                );

                telemetry.update();
            }

        } finally {
            sr.setVelocity(0);
        }
    }
}
