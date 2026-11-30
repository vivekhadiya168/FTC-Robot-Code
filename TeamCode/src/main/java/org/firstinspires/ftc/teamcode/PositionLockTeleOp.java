package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.List;

@TeleOp(name = "Position Lock TeleOp", group = "TeleOp")
public class PositionLockTeleOp extends LinearOpMode {

    private DriveRobot robot;
    private pinpoint odometry;
    private Limelight3A limelight;

    private static final int PIPELINE = 0;
    private static final double DRIVE_POWER = 0.8;

    // Pinpoint: X = forward, Y = left (verify signs on your robot).
    // Positive driveRobot(drive, strafe, turn) is assumed forward, right, turn.
    private static final double X_SIGN = 1.0;
    private static final double Y_SIGN = 1.0;
    private static final double TURN_SIGN = 1.0; // Already verified on your robot

    private static final double KP_X = 0.0020; // per millimeter
    private static final double KP_Y = 0.0020; // per millimeter
    private static final double KP_HEADING = 0.015; // per degree
    private static final double KD_HEADING = 0.001;

    private static final double POSITION_TOLERANCE_MM = 12.0;
    private static final double HEADING_TOLERANCE_DEG = 1.5;
    private static final double MAX_TRANSLATION = 0.30;
    private static final double MAX_TURN = 0.15;
    private static final double MIN_TRANSLATION = 0.10;

    private double targetX, targetY, targetHeading;
    private boolean positionLocked = false;
    private boolean waitingForTagClear = false;
    private boolean previousA = false;
    private double previousHeadingError = 0;
    private long previousTime = 0;

    @Override
    public void runOpMode() {
        robot = new DriveRobot(hardwareMap);
        odometry = new pinpoint(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
        odometry.reset();

        telemetry.addLine("Position Lock Ready - X forward, Y left");
        telemetry.addLine("A: unlock; tag must disappear before relocking");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        try {
            while (opModeIsActive()) {
                odometry.update();
                double x = odometry.getX();
                double y = odometry.getY();
                double heading = odometry.getHeading(); // Degrees, sign negated by pinpoint.java
                boolean tagDetected = isAprilTagDetected();

                boolean aPressed = gamepad1.a && !previousA;
                previousA = gamepad1.a;

                if (aPressed && positionLocked) {
                    positionLocked = false;
                    waitingForTagClear = tagDetected;
                    resetController();
                }
                if (waitingForTagClear && !tagDetected) {
                    waitingForTagClear = false;
                }
                if (!positionLocked && !waitingForTagClear && tagDetected && !gamepad1.a) {
                    targetX = x;
                    targetY = y;
                    targetHeading = heading;
                    positionLocked = true;
                    resetController();
                }

                if (positionLocked) {
                    holdPosition(x, y, heading);
                } else {
                    double drive = -gamepad1.left_stick_y * DRIVE_POWER;
                    double strafe = gamepad1.left_stick_x * DRIVE_POWER;
                    double turn = gamepad1.right_stick_x * DRIVE_POWER;
                    robot.driveRobot(drive, strafe, turn);
                }

                telemetry.addData("AprilTag", tagDetected ? "DETECTED" : "NOT DETECTED");
                telemetry.addData("Position Lock", positionLocked ? "ACTIVE" : "INACTIVE");
                telemetry.addData("Waiting for Tag Clear", waitingForTagClear);
                telemetry.addData("Current X (mm)", "%.1f", x);
                telemetry.addData("Current Y (mm)", "%.1f", y);
                telemetry.addData("Current Heading (deg)", "%.1f", heading);
                if (positionLocked) {
                    telemetry.addData("Target X (mm)", "%.1f", targetX);
                    telemetry.addData("Target Y (mm)", "%.1f", targetY);
                    telemetry.addData("Target Heading (deg)", "%.1f", targetHeading);
                    telemetry.addData("X Error (mm)", "%.1f", targetX - x);
                    telemetry.addData("Y Error (mm)", "%.1f", targetY - y);
                    telemetry.addData("Heading Error (deg)", "%.1f", normalizeAngle(targetHeading - heading));
                }
                telemetry.update();
                idle();
            }
        } finally {
            robot.stopRobot();
            limelight.stop();
        }
    }

    private boolean isAprilTagDetected() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()
                || result.getStaleness() >= 250
                || result.getPipelineIndex() != PIPELINE) {
            return false;
        }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        return tags != null && !tags.isEmpty();
    }

    private void resetController() {
        previousHeadingError = 0;
        previousTime = System.nanoTime();
    }

    private void holdPosition(double x, double y, double heading) {
        double errorX = targetX - x;
        double errorY = targetY - y;
        double headingError = normalizeAngle(targetHeading - heading);

        // Field correction in Pinpoint coordinates: X forward, Y left.
        double fieldX = Math.abs(errorX) > POSITION_TOLERANCE_MM ? KP_X * errorX * X_SIGN : 0;
        double fieldY = Math.abs(errorY) > POSITION_TOLERANCE_MM ? KP_Y * errorY * Y_SIGN : 0;

        // pinpoint.java returns NEGATIVE driver heading, so its positive
        // direction is clockwise (verify on the physical robot).
        double h = Math.toRadians(heading);
        double drive = fieldX * Math.cos(h) - fieldY * Math.sin(h);
        double strafe = -fieldX * Math.sin(h) - fieldY * Math.cos(h);

        // Cap combined translation while preserving commanded direction.
        double magnitude = Math.hypot(drive, strafe);
        if (magnitude > MAX_TRANSLATION) {
            drive *= MAX_TRANSLATION / magnitude;
            strafe *= MAX_TRANSLATION / magnitude;
        } else if (magnitude > 0 && magnitude < MIN_TRANSLATION) {
            drive *= MIN_TRANSLATION / magnitude;
            strafe *= MIN_TRANSLATION / magnitude;
        }

        long now = System.nanoTime();
        double dt = (now - previousTime) / 1_000_000_000.0;
        if (dt <= 0 || dt > 0.1) dt = 0.02;
        previousTime = now;
        double derivative = normalizeAngle(headingError - previousHeadingError) / dt;
        previousHeadingError = headingError;

        double turn = 0;
        if (Math.abs(headingError) > HEADING_TOLERANCE_DEG) {
            turn = TURN_SIGN * clip(KP_HEADING * headingError + KD_HEADING * derivative,
                    -MAX_TURN, MAX_TURN);
        }
        robot.driveRobot(drive, strafe, turn);
    }

    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
