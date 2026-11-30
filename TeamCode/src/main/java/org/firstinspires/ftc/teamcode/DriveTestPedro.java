
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Drive_Test_Pedro")
public class DriveTestPedro extends LinearOpMode {

    // ==============================
    // DRIVE SETTINGS
    // ==============================

    private static final double DRIVE_POWER = 0.8;
    private static final double LOCK_THRESHOLD = 0.8;

    // ==============================
    // ROBOT CLASSES
    // ==============================

    private Follower follower;

    private Intake intake;
    private Shooter shooter;
    private Stopper stopper;
    private RGB rgb;
    private Turret turret;
    private Hudder hudder;

    private LimelightTurretTracking limelightTracking;

    // ==============================
    // POSITION LOCK
    // ==============================

    private boolean positionLocked = false;
    private Pose lockedPose = null;

    private boolean previousLockUp = false;
    private boolean previousLockDown = false;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    @Override
    public void runOpMode() {

        // ==============================
        // INITIALIZE PEDRO
        // ==============================

        follower = Constants.create(hardwareMap);

        follower.setPose(
                PoseFactory.degrees().of(0, 0, 0)
        );

        // ==============================
        // INITIALIZE MECHANISMS
        // ==============================

        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        stopper = new Stopper(hardwareMap);
        rgb = new RGB(hardwareMap);
        turret = new Turret(hardwareMap);
        hudder = new Hudder(hardwareMap);

        limelightTracking =
                new LimelightTurretTracking(hardwareMap);

        // ==============================
        // INITIAL STATUS
        // ==============================

        telemetry.addLine("Pedro Robot Ready");
        telemetry.addLine("Right Stick: Drive / Strafe");
        telemetry.addLine("Left Stick X: Turn");
        telemetry.addLine("Left Stick UP: Lock");
        telemetry.addLine("Left Stick DOWN: Unlock");
        telemetry.addLine("D-pad UP: Auto Turret");
        telemetry.addLine("D-pad DOWN: Manual Turret");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        limelightTracking.start();

        try {

            while (opModeIsActive()) {

                // ==============================
                // GAMEPAD DRIVE INPUT
                // ==============================

                double drive =
                        -gamepad1.right_stick_y * DRIVE_POWER;

                double strafe =
                        gamepad1.right_stick_x * DRIVE_POWER;

                double turn =
                        gamepad1.left_stick_x * DRIVE_POWER;

                // ==============================
                // UPDATE LIMELIGHT
                // ==============================

                limelightTracking.update();

                // ==============================
                // POSITION LOCK BUTTONS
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
                // UNLOCK POSITION
                // ==============================

                if (lockDownPressed) {

                    positionLocked = false;
                    lockedPose = null;

                    follower.manual(0, 0, 0);
                }

                // ==============================
                // LOCK POSITION
                // ==============================

                else if (lockUpPressed
                        && limelightTracking.isTagDetected()
                        && !positionLocked) {

                    lockedPose = follower.pose();

                    follower.hold(lockedPose);

                    positionLocked = true;
                }

                // ==============================
                // PEDRO MANUAL DRIVE
                // ==============================

                if (!positionLocked) {

                    follower.manual(
                            drive,
                            strafe,
                            turn
                    );
                }

                // ==============================
                // UPDATE PEDRO
                // ==============================

                follower.update();

                // ==============================
                // INTAKE CONTROL
                // ==============================

                intake.controlIntake(
                        gamepad1.left_bumper,
                        gamepad1.left_trigger
                );

                // ==============================
                // SHOOTER CONTROL
                // ==============================

                shooter.controlShooter(
                        gamepad1.right_bumper
                );

                // ==============================
                // RGB CONTROL
                // ==============================

                if (!gamepad1.right_bumper) {

                    rgb.turnOff();

                } else if (shooter.isAtTargetVelocity()) {

                    rgb.setReady();

                } else {

                    rgb.setAccelerating();
                }

                // ==============================
                // STOPPER CONTROL
                // ==============================

                stopper.controlStopper(
                        gamepad1.b,
                        gamepad1.x
                );

                // ==============================
                // TURRET TRACKING BUTTONS
                // ==============================

                boolean dpadUpPressed =
                        gamepad1.dpad_up && !previousDpadUp;

                boolean dpadDownPressed =
                        gamepad1.dpad_down && !previousDpadDown;

                previousDpadUp = gamepad1.dpad_up;
                previousDpadDown = gamepad1.dpad_down;

                if (dpadDownPressed) {

                    limelightTracking.disableTracking();

                } else if (dpadUpPressed) {

                    limelightTracking.enableTracking();
                }

                // ==============================
                // MANUAL TURRET
                // ==============================

                if (!limelightTracking.isTrackingEnabled()) {

                    turret.controlTurret(
                            gamepad1.dpad_left,
                            gamepad1.dpad_right
                    );
                }

                // ==============================
                // HUDDER CONTROL
                // ==============================

                hudder.controlHudder(
                        gamepad1.y,
                        gamepad1.a
                );

                // ==============================
                // DRIVE TELEMETRY
                // ==============================

                telemetry.addLine("Pedro Drive");

                telemetry.addData("Drive", drive);
                telemetry.addData("Strafe", strafe);
                telemetry.addData("Turn", turn);

                telemetry.addData(
                        "Mode",
                        positionLocked ? "LOCKED" : "MANUAL"
                );

                telemetry.addData(
                        "Pedro Mode",
                        follower.mode()
                );

                telemetry.addData(
                        "X",
                        "%.2f",
                        follower.pose().x()
                );

                telemetry.addData(
                        "Y",
                        "%.2f",
                        follower.pose().y()
                );

                // ==============================
                // POSITION LOCK TELEMETRY
                // ==============================

                if (positionLocked && lockedPose != null) {

                    double error = Math.hypot(
                            lockedPose.x() - follower.pose().x(),
                            lockedPose.y() - follower.pose().y()
                    );

                    telemetry.addData(
                            "Position Error",
                            "%.2f",
                            error
                    );
                }

                // ==============================
                // SHOOTER TELEMETRY
                // ==============================

                telemetry.addLine("Shooter");

                telemetry.addData(
                        "Target Velocity",
                        shooter.getTargetVelocity()
                );

                telemetry.addData(
                        "SR Velocity",
                        shooter.getSRVelocity()
                );

                telemetry.addData(
                        "SL Velocity",
                        shooter.getSLVelocity()
                );

                telemetry.addData(
                        "Shooter Ready",
                        shooter.isAtTargetVelocity()
                );

                // ==============================
                // MECHANISM TELEMETRY
                // ==============================

                telemetry.addData(
                        "Stopper",
                        stopper.getPosition()
                );

                telemetry.addData(
                        "RGB",
                        rgb.getPosition()
                );

                telemetry.addData(
                        "Hudder",
                        hudder.getPosition()
                );

                // ==============================
                // LIMELIGHT TELEMETRY
                // ==============================

                telemetry.addLine("Limelight");

                telemetry.addData(
                        "AprilTag Detected",
                        limelightTracking.isTagDetected()
                );

                telemetry.addData(
                        "Turret Mode",
                        limelightTracking.isTrackingEnabled()
                                ? "AUTO" : "MANUAL"
                );

                telemetry.addData(
                        "AprilTag tx",
                        limelightTracking.getTx()
                );

                telemetry.update();
            }

        } finally {

            // ==============================
            // SAFETY STOP
            // ==============================

            follower.stop();
            follower.update();

            intake.stopIntake();
            shooter.stopShooter();

            stopper.resetStopper();
            rgb.turnOff();

            limelightTracking.stop();
            turret.stopTurret();

            hudder.resetHudder();
        }
    }
}
