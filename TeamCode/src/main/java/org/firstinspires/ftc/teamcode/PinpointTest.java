package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Pinpoint_Test")
public class PinpointTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        pinpoint odometry = new pinpoint(hardwareMap);
        odometry.reset();

        telemetry.addLine("Pinpoint Test Ready");
        telemetry.addLine("Move the robot by hand and observe X, Y and Heading.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            odometry.update();

            telemetry.addData("X (mm)", "%.2f", odometry.getX());
            telemetry.addData("Y (mm)", "%.2f", odometry.getY());
            telemetry.addData("Heading (deg)", "%.2f", odometry.getHeading());
            telemetry.addLine("Move forward, right, then rotate; note which values change.");
            telemetry.update();
            idle();
        }
    }
}
