package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Pinpoint Hand Test", group = "Test")
public class PinpointHandTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        pinpoint odometry = new pinpoint(hardwareMap);

        telemetry.addLine("Pinpoint Hand Test Ready");
        telemetry.addLine("Press START, then move robot by hand.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        odometry.reset();

        while (opModeIsActive()) {
            odometry.update();

            telemetry.addLine("--- PINPOINT POSITION ---");
            telemetry.addData("X (mm)", "%.2f", odometry.getX());
            telemetry.addData("Y (mm)", "%.2f", odometry.getY());
            telemetry.addData("Heading (degrees)", "%.2f", odometry.getHeading());
            telemetry.addLine("Move forward, right, then rotate by hand.");
            telemetry.update();
            idle();
        }
    }
}
