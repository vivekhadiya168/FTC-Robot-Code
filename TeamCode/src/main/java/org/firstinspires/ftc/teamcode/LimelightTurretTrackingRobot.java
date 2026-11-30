
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Limelight Turret Tracking", group = "Vision")
public class LimelightTurretTrackingRobot extends LinearOpMode {

    private LimelightTurretTracking tracking;

    @Override
    public void runOpMode() {

        tracking = new LimelightTurretTracking(hardwareMap);

        telemetry.addLine("Limelight Turret Tracking Ready");
        telemetry.addLine("D-pad UP: Enable Tracking");
        telemetry.addLine("D-pad DOWN: Disable Tracking");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            tracking.stop();
            return;
        }

        tracking.start();

        try {
            while (opModeIsActive()) {

                // Update AprilTag detection and turret tracking
                tracking.update();

                // Enable tracking when AprilTag is detected
                if (gamepad1.dpad_up) {
                    tracking.enableTracking();
                }

                // Disable tracking
                if (gamepad1.dpad_down) {
                    tracking.disableTracking();
                }

                // TELEMETRY
                telemetry.addData(
                        "AprilTag Detected",
                        tracking.isTagDetected()
                );

                telemetry.addData(
                        "Tracking Mode",
                        tracking.isTrackingEnabled() ? "AUTO" : "OFF"
                );

                telemetry.addData(
                        "AprilTag tx",
                        "%.2f",
                        tracking.getTx()
                );

                telemetry.addData(
                        "Turret Power",
                        "%.3f",
                        tracking.getTrackingPower()
                );

                telemetry.update();
            }
        }
        finally {
            tracking.stop();
        }
    }
}
