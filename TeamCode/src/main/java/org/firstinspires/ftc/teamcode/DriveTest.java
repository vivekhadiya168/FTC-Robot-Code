package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Drive_Test")
public class DriveTest extends LinearOpMode {

    double drive_power = 0.8;

    private DriveRobot robot;
    private Intake intake;
    private Shooter shooter;
    private Stopper stopper;
    private RGB rgb;
    private pinpoint pinpoint;
    private LimelightTurretTracking turret;
    private Hudder hudder;

    private PedroPositionLock positionLock;

    // ==============================
    // BUTTON EDGE DETECTION
    // ==============================

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    private boolean previousLockUp = false;
    private boolean previousLockDown = false;

    private static final double LOCK_THRESHOLD = 0.8;

    @Override
    public void runOpMode() {

        // ==============================
        // INITIALIZE ROBOT
        // ==============================

        robot = new DriveRobot(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        stopper = new Stopper(hardwareMap);
        rgb = new RGB(hardwareMap);
        pinpoint = new pinpoint(hardwareMap);
        turret = new LimelightTurretTracking(hardwareMap);
        // Turret is physically aligned to 0 degrees at INIT.
        turret.resetEncoder();
        hudder = new Hudder(hardwareMap);

        // ==============================
        // INITIALIZE PEDRO + LIMELIGHT
        // ==============================

        positionLock = new PedroPositionLock(hardwareMap);


        // Restore BRAKE after Pedro drivetrain initialization.
        setDriveBrakeMode();

        telemetry.addLine("Robot Ready");
        telemetry.addLine("Left Stick UP: Pedro Lock");
        telemetry.addLine("Left Stick DOWN: Pedro Unlock");
        telemetry.addLine("D-pad UP: Turret Auto Tracking");
        telemetry.addLine("D-pad DOWN: Turret Manual");
        telemetry.update();

        // Keep robot stationary during calibration
        pinpoint.reset();

        waitForStart();

        if (isStopRequested()) {
            positionLock.stop();
            robot.stopRobot();
            turret.stop();
            return;
        }

        turret.start();

        try {
            while (opModeIsActive()) {

                // ==============================
                // DRIVE INPUT
                // ==============================

                double drive =
                        -gamepad1.left_stick_y * drive_power;

                double strafe =
                        gamepad1.left_stick_x * drive_power;

                double turn =
                        gamepad1.right_stick_x * drive_power;

                // ==============================
                // LIMELIGHT UPDATE FOR TAG DETECTION
                // ==============================

                turret.update();

                // ==============================
                // PEDRO POSITION LOCK INPUT
                // ==============================

                boolean lockUp =
                        gamepad1.right_stick_y < -LOCK_THRESHOLD;

                boolean lockDown =
                        gamepad1.right_stick_y > LOCK_THRESHOLD;

                boolean lockUpPressed =
                        lockUp && !previousLockUp;

                boolean lockDownPressed =
                        lockDown && !previousLockDown;

                previousLockUp = lockUp;
                previousLockDown = lockDown;

                if (lockDownPressed) {
                    positionLock.unlock();
                } else if (lockUpPressed
                        && turret.isTagDetected()
                        && !positionLock.isLocked()) {
                    positionLock.lock();
                }

                // ==============================
                // EXCLUSIVE DRIVE CONTROL
                // ==============================

                if (positionLock.isLocked()) {
                    // Only Pedro sends drivetrain commands.
                    positionLock.update();
                } else {
                    // Pedro updates localization only.
                    positionLock.update();

                    // DriveRobot is the last/only motor power writer.
                    if (Math.abs(drive) < 0.05
                            && Math.abs(strafe) < 0.05
                            && Math.abs(turn) < 0.05) {
                        robot.stopRobot();
                    } else {
                        robot.driveRobot(drive, strafe, turn);
                    }
                }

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

                }
                else if (shooter.isAtTargetVelocity()) {

                    rgb.setReady();

                }
                else {

                    rgb.setAccelerating();
                }

                // ==============================
                // STOPPER SERVO CONTROL
                // ==============================

                stopper.controlStopper(
                        gamepad1.b,
                        gamepad1.x
                );

                // ==============================
                // LIMELIGHT TURRET TRACKING
                // ==============================

                boolean dpadUpPressed =
                        gamepad1.dpad_up && !previousDpadUp;

                boolean dpadDownPressed =
                        gamepad1.dpad_down && !previousDpadDown;

                previousDpadUp = gamepad1.dpad_up;
                previousDpadDown = gamepad1.dpad_down;

                if (dpadDownPressed) {

                    turret.disableTracking();

                }
                else if (dpadUpPressed) {

                    turret.enableTracking();
                }

                // ==============================
                // MANUAL TURRET CONTROL
                // ==============================

                if (!turret.isTrackingEnabled()) {

                    turret.controlTurret(
                            gamepad1.dpad_left,
                            gamepad1.dpad_right
                    );
                }

                // ==============================
                // HUDDER SERVO CONTROL
                // ==============================

                hudder.controlHudder(
                        gamepad1.y,
                        gamepad1.a
                );

                // ==============================
                // PINPOINT UPDATE
                // ==============================

                pinpoint.update();

                double x = pinpoint.getX();
                double y = pinpoint.getY();
                double heading = pinpoint.getHeading();

                // ==============================
                // DRIVE TELEMETRY
                // ==============================

                telemetry.addLine("Robot Movement");

                telemetry.addData("Drive", drive);
                telemetry.addData("Strafe", strafe);
                telemetry.addData("Turn", turn);

                // ==============================
                // INTAKE TELEMETRY
                // ==============================

                telemetry.addLine("Intake Controls");

                telemetry.addData(
                        "Intake Reverse",
                        gamepad1.left_bumper
                );

                telemetry.addData(
                        "Intake Forward",
                        gamepad1.left_trigger > 0.1
                );

                // ==============================
                // SHOOTER TELEMETRY
                // ==============================

                telemetry.addLine("Shooter Controls");

                telemetry.addData(
                        "Shooter Active",
                        gamepad1.right_bumper
                );

                telemetry.addData(
                        "Target Velocity",
                        "%.0f ticks/sec",
                        shooter.getTargetVelocity()
                );

                telemetry.addData(
                        "SR Actual Velocity",
                        "%.1f ticks/sec",
                        shooter.getSRVelocity()
                );

                telemetry.addData(
                        "SL Actual Velocity",
                        "%.1f ticks/sec",
                        shooter.getSLVelocity()
                );

                if (shooter.getSRReachTime() >= 0) {

                    telemetry.addData(
                            "SR Reach Time",
                            "%.3f seconds",
                            shooter.getSRReachTime()
                    );

                }
                else {

                    telemetry.addData(
                            "SR Reach Time",
                            "Not reached"
                    );
                }

                if (shooter.getSLReachTime() >= 0) {

                    telemetry.addData(
                            "SL Reach Time",
                            "%.3f seconds",
                            shooter.getSLReachTime()
                    );

                }
                else {

                    telemetry.addData(
                            "SL Reach Time",
                            "Not reached"
                    );
                }

                if (shooter.isShooterRunning()) {

                    telemetry.addData(
                            "Elapsed Time",
                            "%.3f seconds",
                            shooter.getElapsedTime()
                    );
                }

                // ==============================
                // RGB TELEMETRY
                // ==============================

                telemetry.addLine("RGB Status");

                boolean shooterReady =
                        shooter.isAtTargetVelocity();

                telemetry.addData(
                        "Shooter Ready",
                        shooterReady ? "YES" : "NO"
                );

                if (!gamepad1.right_bumper) {

                    telemetry.addData("RGB Light", "OFF");

                }
                else if (shooterReady) {

                    telemetry.addData("RGB Light", "GREEN");

                }
                else {

                    telemetry.addData("RGB Light", "RED");
                }

                telemetry.addData(
                        "RGB Position",
                        rgb.getPosition()
                );

                // ==============================
                // STOPPER TELEMETRY
                // ==============================

                telemetry.addLine("Stopper Servo");

                telemetry.addData(
                        "Stopper Position",
                        stopper.getPosition()
                );

                telemetry.addData("B Button", gamepad1.b);
                telemetry.addData("X Button", gamepad1.x);

                // ==============================
                // TURRET TELEMETRY
                // ==============================

                telemetry.addLine("Turret Motor");

                telemetry.addData("Turret Ticks", turret.getCurrentTicks());
                telemetry.addData("Turret Angle", "%.2f", turret.getCurrentAngle());
                telemetry.addData("Turret Min Ticks", -1189);
                telemetry.addData("Turret Max Ticks", 1189);

                telemetry.addData(
                        "Turret Power",
                        turret.getPower()
                );

                telemetry.addData(
                        "D-pad Right",
                        gamepad1.dpad_right
                );

                telemetry.addData(
                        "D-pad Left",
                        gamepad1.dpad_left
                );

                // ==============================
                // LIMELIGHT TELEMETRY
                // ==============================

                telemetry.addLine("Limelight Tracking");

                telemetry.addData(
                        "AprilTag Detected",
                        turret.isTagDetected()
                );

                telemetry.addData(
                        "Turret Mode",
                        turret.isTrackingEnabled()
                                ? "AUTO" : "MANUAL"
                );

                telemetry.addData(
                        "AprilTag tx",
                        "%.2f",
                        turret.getTx()
                );

                // ==============================
                // PEDRO TELEMETRY
                // ==============================

                telemetry.addLine("Pedro Position Lock");

                telemetry.addData(
                        "Position Locked",
                        positionLock.isLocked()
                );

                telemetry.addData(
                        "Pedro Mode",
                        positionLock.getMode()
                );

                telemetry.addData(
                        "Pedro X",
                        "%.2f",
                        positionLock.getPose().x()
                );

                telemetry.addData(
                        "Pedro Y",
                        "%.2f",
                        positionLock.getPose().y()
                );

                if (positionLock.isLocked()) {

                    telemetry.addData(
                            "Position Error",
                            "%.2f",
                            Math.hypot(
                                    positionLock.getLockedPose().x()
                                            - positionLock.getPose().x(),
                                    positionLock.getLockedPose().y()
                                            - positionLock.getPose().y()
                            )
                    );
                }

                // ==============================
                // HUDDER TELEMETRY
                // ==============================

                telemetry.addLine("Hudder Servo");

                telemetry.addData(
                        "Hudder Position",
                        hudder.getPosition()
                );

                telemetry.addData(
                        "Gamepad 1 Y",
                        gamepad2.y
                );

                telemetry.addData(
                        "Gamepad 1 A",
                        gamepad2.a
                );

                // ==============================
                // PINPOINT TELEMETRY
                // ==============================

                telemetry.addLine("Pinpoint Readings");

                telemetry.addData(
                        "X Distance",
                        "%.1f mm", x
                );

                telemetry.addData(
                        "Y Distance",
                        "%.1f mm", y
                );

                telemetry.addData(
                        "Heading",
                        "%.1f degrees", heading
                );

                telemetry.update();
            }

        } finally {

            // ==============================
            // SAFETY STOP
            // ==============================

            positionLock.stop();
            robot.stopRobot();

            intake.stopIntake();
            shooter.stopShooter();

            stopper.resetStopper();
            rgb.turnOff();

            turret.stop();

            hudder.resetHudder();
        }
    }

    // ==============================
    // RESTORE DRIVE MOTOR BRAKE MODE
    // ==============================

    private void setDriveBrakeMode() {
        String[] motorNames = {"FL", "FR", "BL", "BR"};
        for (String name : motorNames) {
            hardwareMap.get(DcMotor.class, name)
                    .setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }
}