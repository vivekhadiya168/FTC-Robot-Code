package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import java.util.List;

/**
 * Any-AprilTag relative pose lock using Limelight 3A only (no Pinpoint).
 * Dashboard must contain the real camera-to-robot mounting transform.
 * Test drive directions at low power before using on the field.
 */
@TeleOp(name = "Limelight_Position_Lock", group = "Test")
public class PositionLockLimelight extends LinearOpMode {

    private static final int PIPELINE = 0;
    private static final long MAX_STALENESS_MS = 250;

    // Starting values only: tune after verifying the direction of each axis.
    private static final double KP_TRANSLATION = 0.45; // motor power / meter
    private static final double KP_TURN = 0.012;       // motor power / degree
    private static final double MAX_MOVE = 0.20;
    private static final double MAX_TURN = 0.15;
    private static final double POSITION_TOLERANCE_M = 0.025;
    private static final double HEADING_TOLERANCE_DEG = 2.0;

    // Change one sign at a time if the robot moves AWAY from the saved pose.
    // Sign choices depend on DriveRobot motor conventions and tag-space axes.
    private static final double FORWARD_SIGN = 1.0;
    private static final double STRAFE_SIGN = 1.0;
    private static final double TURN_SIGN = 1.0;

    private DriveRobot robot;
    private Limelight3A limelight;
    private boolean locked = false;
    private boolean waitingForTagClear = false;
    private boolean previousA = false;
    private double targetX, targetZ, targetYaw;
    private int lockedTagId = -1;

    @Override
    public void runOpMode() {
        robot = new DriveRobot(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();

        telemetry.addLine("Any-AprilTag pose lock ready");
        telemetry.addLine("A = unlock; tag must leave view before relock");
        telemetry.addLine("Test with wheels raised first");
        telemetry.update();

        try {
            waitForStart();
            if (isStopRequested()) return;

            while (opModeIsActive()) {
                TagPose detected = getVisibleTagPose(locked ? lockedTagId : -1);
                Pose3D pose = detected == null ? null : detected.pose;
                boolean visible = pose != null;
                boolean aPressed = gamepad1.a && !previousA;
                previousA = gamepad1.a;

                if (aPressed && locked) {
                    locked = false;
                    waitingForTagClear = true;
                    lockedTagId = -1;
                    robot.stopRobot();
                }
                if (waitingForTagClear && getVisibleTagPose(-1) == null) {
                    waitingForTagClear = false;
                }

                if (!locked && !waitingForTagClear && visible) {
                    lockedTagId = detected.id;
                    targetX = pose.getPosition().toUnit(DistanceUnit.METER).x;
                    targetZ = pose.getPosition().toUnit(DistanceUnit.METER).z;
                    targetYaw = pose.getOrientation().getYaw(AngleUnit.DEGREES);
                    locked = true;
                }

                double errorX = 0, errorZ = 0, errorYaw = 0;
                double drive = 0, strafe = 0, turn = 0;

                if (locked && visible) {
                    double x = pose.getPosition().toUnit(DistanceUnit.METER).x;
                    double z = pose.getPosition().toUnit(DistanceUnit.METER).z;
                    double yaw = pose.getOrientation().getYaw(AngleUnit.DEGREES);

                    errorX = targetX - x;
                    errorZ = targetZ - z;
                    errorYaw = wrapDegrees(targetYaw - yaw);

                    // Rotate the target-frame displacement into the current robot frame.
                    // Target-space X and Z are the horizontal axes of the tag pose.
                    double angle = Math.toRadians(yaw);
                    double robotRight = errorX * Math.cos(angle) - errorZ * Math.sin(angle);
                    double robotForward = errorX * Math.sin(angle) + errorZ * Math.cos(angle);

                    if (Math.hypot(errorX, errorZ) > POSITION_TOLERANCE_M) {
                        drive = clip(FORWARD_SIGN * KP_TRANSLATION * robotForward, -MAX_MOVE, MAX_MOVE);
                        strafe = clip(STRAFE_SIGN * KP_TRANSLATION * robotRight, -MAX_MOVE, MAX_MOVE);
                    }
                    if (Math.abs(errorYaw) > HEADING_TOLERANCE_DEG) {
                        turn = clip(TURN_SIGN * KP_TURN * errorYaw, -MAX_TURN, MAX_TURN);
                    }
                    robot.driveRobot(drive, strafe, turn);
                } else if (locked) {
                    // Tag lost: never use stale pose to drive.
                    robot.stopRobot();
                } else {
                    // Normal manual driving while unlocked.
                    robot.driveRobot(-gamepad1.left_stick_y * 0.5,
                            gamepad1.left_stick_x * 0.5,
                            gamepad1.right_stick_x * 0.5);
                }

                telemetry.addData("AprilTag", visible ? "VISIBLE" : "NOT VISIBLE");
                telemetry.addData("Locked tag ID", lockedTagId);
                telemetry.addData("Lock", locked ? "ACTIVE" : "OFF");
                telemetry.addData("Wait for tag to disappear", waitingForTagClear);
                if (pose != null) {
                    telemetry.addData("Robot X (target m)", "%.3f", pose.getPosition().toUnit(DistanceUnit.METER).x);
                    telemetry.addData("Robot Z (target m)", "%.3f", pose.getPosition().toUnit(DistanceUnit.METER).z);
                    telemetry.addData("Robot yaw (deg)", "%.1f", pose.getOrientation().getYaw(AngleUnit.DEGREES));
                }
                if (locked) {
                    telemetry.addData("Saved X / Z", "%.3f / %.3f", targetX, targetZ);
                    telemetry.addData("Saved yaw", "%.1f", targetYaw);
                    telemetry.addData("Error X / Z (m)", "%.3f / %.3f", errorX, errorZ);
                    telemetry.addData("Error yaw (deg)", "%.1f", errorYaw);
                    telemetry.addData("Drive / Strafe / Turn", "%.2f / %.2f / %.2f", drive, strafe, turn);
                }
                telemetry.update();
                idle();
            }
        } finally {
            robot.stopRobot();
            limelight.stop();
        }
    }

    private static class TagPose {
        final int id;
        final Pose3D pose;
        TagPose(int id, Pose3D pose) {
            this.id = id;
            this.pose = pose;
        }
    }

    // requiredId = -1: accept any valid AprilTag. Otherwise keep using the
    // same tag as when the pose was saved; never switch reference frames.
    private TagPose getVisibleTagPose(int requiredId) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() ||
                result.getStaleness() >= MAX_STALENESS_MS ||
                result.getPipelineIndex() != PIPELINE) return null;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return null;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (requiredId != -1 && tag.getFiducialId() != requiredId) continue;
            Pose3D candidate = tag.getRobotPoseTargetSpace();
            if (candidate == null) continue;
            double x = candidate.getPosition().toUnit(DistanceUnit.METER).x;
            double z = candidate.getPosition().toUnit(DistanceUnit.METER).z;
            double yaw = candidate.getOrientation().getYaw(AngleUnit.DEGREES);
            if (!Double.isFinite(x) || !Double.isFinite(z) || !Double.isFinite(yaw)) continue;
            return new TagPose(tag.getFiducialId(), candidate);
        }
        return null;
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
