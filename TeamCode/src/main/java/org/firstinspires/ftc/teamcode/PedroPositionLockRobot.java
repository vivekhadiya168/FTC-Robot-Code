
package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Pedro Position Lock Robot", group = "Test")
public class PedroPositionLockRobot extends LinearOpMode {

    // ==============================
    // ROBOT COMPONENTS
    // ==============================

    private DriveRobot robot;
    private PedroPositionLock positionLock;
    private Limelight3A limelight;

    // ==============================
    // SETTINGS
    // ==============================

    private static final double DRIVE_POWER = 0.8;
    private static final double LOCK_THRESHOLD = 0.8;

    private static final int PIPELINE = 0;
    private static final double MAX_STALENESS_MS = 250.0;

    // ==============================
    // JOYSTICK BUTTON DETECTION
    // ==============================

    private boolean previousLockUp = false;
    private boolean previousLockDown = false;

    @Override
    public void runOpMode() {

        // ==============================
        // INITIALIZE ROBOT
        // ==============================

        robot = new DriveRobot(hardwareMap);

        positionLock = new PedroPositionLock(hardwareMap);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.pipelineSwitch(PIPELINE);

        // ==============================
        // READY TELEMETRY
        // ==============================

        telemetry.addLine("Pedro Position Lock Ready");
        telemetry.addLine("Right Stick: Drive / Strafe");
        telemetry.addLine("Left Stick X: Turn");
        telemetry.addLine("Left Stick UP: Lock");
        telemetry.addLine("Left Stick DOWN: Unlock");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            robot.stopRobot();
            positionLock.stop();
            return;
        }

        limelight.start();

        try {

            // ==============================
            // MAIN TELEOP LOOP
            // ==============================

            while (opModeIsActive()) {

                // ==============================
                // READ DRIVE INPUT
                // ==============================

                double drive =
                        -gamepad1.right_stick_y * DRIVE_POWER;

                double strafe =
                        gamepad1.right_stick_x * DRIVE_POWER;

                double turn =
                        gamepad1.left_stick_x * DRIVE_POWER;

                // ==============================
                // APRILTAG DETECTION
                // ==============================

                LLResult result = limelight.getLatestResult();

                boolean tagDetected =
                        result != null
                                && result.isValid()
                                && result.getPipelineIndex() == PIPELINE
                                && result.getStaleness() <= MAX_STALENESS_MS
                                && result.getFiducialResults() != null
                                && !result.getFiducialResults().isEmpty();

                // ==============================
                // LEFT JOYSTICK UP / DOWN
                // ==============================

                boolean lockUp =
                        gamepad1.left_stick_y < -LOCK_THRESHOLD;

                boolean lockDown =
                        gamepad1.left_stick_y > LOCK_THRESHOLD;

                boolean lockUpPressed =
                        lockUp && !previousLockUp;

                boolean lockDownPressed =
                        lockDown && !previousLockDown;

                previousLockUp = lockUp;
                previousLockDown = lockDown;

                // ==============================
                // UPDATE PEDRO LOCALIZATION
                // ==============================

                positionLock.update();

                // ==============================
                // LOCK / UNLOCK CONTROL
                // ==============================

                if (lockDownPressed) {

                    // Return to manual driving
                    positionLock.unlock();

                }
                else if (lockUpPressed && tagDetected) {

                    // Save current robot position
                    positionLock.lock();
                }

                // ==============================
                // MANUAL DRIVING
                // ==============================

                if (!positionLock.isLocked()) {

                    robot.driveRobot(
                            drive,
                            strafe,
                            turn
                    );
                }

                // ==============================
                // TELEMETRY
                // ==============================

                Pose currentPose = positionLock.getPose();

                telemetry.addLine("Robot Movement");

                telemetry.addData("Drive", "%.2f", drive);
                telemetry.addData("Strafe", "%.2f", strafe);
                telemetry.addData("Turn", "%.2f", turn);

                telemetry.addLine("Limelight");

                telemetry.addData(
                        "AprilTag",
                        tagDetected ? "DETECTED" : "NOT DETECTED"
                );

                telemetry.addLine("Pedro Position Lock");

                telemetry.addData(
                        "Mode",
                        positionLock.isLocked()
                                ? "LOCKED" : "MANUAL"
                );

                telemetry.addData(
                        "Pedro Mode",
                        positionLock.getMode()
                );

                telemetry.addData(
                        "Current X",
                        "%.2f",
                        currentPose.x()
                );

                telemetry.addData(
                        "Current Y",
                        "%.2f",
                        currentPose.y()
                );

                telemetry.addData(
                        "Heading",
                        "%.2f degrees",
                        Math.toDegrees(currentPose.heading())
                );

                // ==============================
                // LOCKED POSITION TELEMETRY
                // ==============================

                if (positionLock.isLocked()) {

                    Pose target = positionLock.getLockedPose();

                    double errorX =
                            target.x() - currentPose.x();

                    double errorY =
                            target.y() - currentPose.y();

                    double positionError =
                            Math.hypot(errorX, errorY);

                    telemetry.addData(
                            "Locked X",
                            "%.2f",
                            target.x()
                    );

                    telemetry.addData(
                            "Locked Y",
                            "%.2f",
                            target.y()
                    );

                    telemetry.addData(
                            "Position Error",
                            "%.2f",
                            positionError
                    );
                }

                telemetry.addLine("--------------------");
                telemetry.addLine("Left Stick UP = LOCK");
                telemetry.addLine("Left Stick DOWN = UNLOCK");

                telemetry.update();
            }

        } finally {

            // ==============================
            // SAFETY STOP
            // ==============================

            robot.stopRobot();
            positionLock.stop();
            limelight.stop();
        }
    }
}
