package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "autonomous4", group = "Autonomous")
public class Autonomous4 extends LinearOpMode {
    // ============================================================
    // SECTION 1 - HARDWARE DEVICES
    // ============================================================
    private Follower follower;
    private DcMotor intake;
    private DcMotor turret;
    private Limelight3A limelight;
    private DcMotorEx SR, SL;
    private Servo rgb, stopper;

    // ============================================================
    // SECTION 2 - MOTOR POWER, SHOOTER VELOCITY AND PIDF
    // ============================================================
    private static final double INTAKE_POWER = -0.6;
    private static final double SHOOTER_VELOCITY = 1100;
    private static final double SHOOTER_P = 18.0;
    private static final double SHOOTER_I = 0.09;
    private static final double SHOOTER_D = 0.0;
    private static final double SHOOTER_F = 12.0;

    // Turret: measured 2378 ticks per 360 degrees.
    // Physical turret must be aligned to 0 degrees before INIT.
    private static final double TURRET_TICKS_PER_DEGREE = 2378.0 / 360.0;
    private static final int TURRET_MIN_TICKS = -1189;
    private static final int TURRET_MAX_TICKS = 1189;
    private static final double TURRET_AUTO_POWER = 0.50;
    private static final int TURRET_TOLERANCE_TICKS = 5;
    private int turretTargetTicks = 0;

    // Same AprilTag tracking settings as LimelightTurretTracking.java.
    private static final int LIMELIGHT_PIPELINE = 0;
    private static final double TRACKING_KP = 0.035;
    private static final double TRACKING_MAX_POWER = 0.70;
    private static final double TRACKING_DEADBAND_DEG = 1.5;
    private static final double TRACKING_MAX_STALENESS_MS = 250.0;
    private static final double TRACKING_TURN_SIGN = -1.0;
    private boolean turretTrackingActive = false;
    private boolean tagDetected = false;
    private double tagTx = 0;
    private double trackingPower = 0;

    // RGB colors from the working RGB.java class
    private static final double RGB_RED = 0.277;
    private static final double RGB_GREEN = 0.500;
    private static final double VELOCITY_TOLERANCE = 50.0;
    private double pathRgbPosition = 0.0;
    private boolean shooterCommanded = false;

    // ============================================================
    // SECTION 3 - PEDRO PATHING POSES (SHOOT3 X/Y UPDATED)
    // ============================================================
    private String currentAction = "Ready";
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(60, 10, 90);
    private final Pose shoot1 = poseFactory.of(60.1, 10, 90);
    private final Pose intake1 = poseFactory.of(10, 10, 180);
    private final Pose shoot2Start = poseFactory.of(10, 10, 180);
    private final Pose shoot2 = poseFactory.of(38.2789, 128.259, 90);
    private final Pose shoot3 = poseFactory.of(40, 130, 52.9826);
    private final Pose intake2 = poseFactory.of(12, 48, 180);
    private final Pose intake2Control1 = poseFactory.of(9.8162, 113.725, 0);
    private final Pose intake2Control2 = poseFactory.of(55.2434, 46.8605, 0);
    private final Pose intake2Segment1Heading = poseFactory.of(12, 48, 90);
    private final Pose intake2Segment2Start = poseFactory.of(12, 48, 90);
    private final Pose intake2Segment2End = poseFactory.of(12, 48, 180);
    private final Pose shoot4 = poseFactory.of(60, 36, 165.9638);
    private final Pose finalPose = poseFactory.of(8, 96, 92.5096);
    private final Pose finalPoseControl1 = poseFactory.of(10.3493, 42.3974, 0);

    // Set a new turret target without blocking Pedro Pathing.
    // RUN_TO_POSITION continues in parallel with the drive path.
    private void setTurretAngle(double degrees) {
        int ticks = (int) Math.round(degrees * TURRET_TICKS_PER_DEGREE);
        turretTargetTicks = Math.max(TURRET_MIN_TICKS,
                Math.min(TURRET_MAX_TICKS, ticks));
        turret.setTargetPosition(turretTargetTicks);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(TURRET_AUTO_POWER);
    }

    private Command turretAngle(double degrees) {
        return Command.build()
                .setStart(() -> setTurretAngle(degrees))
                .setDone(() -> true)
                .setEnd(endCondition -> {});
    }

    // During stationary mechanism stages, track AprilTags instead of
    // RUN_TO_POSITION. Outside these stages, path angle commands apply.
    private void beginTurretTracking() {
        turret.setPower(0);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretTrackingActive = true;
        tagDetected = false;
        tagTx = 0;
        trackingPower = 0;
    }

    private void updateTurretTracking() {
        if (!turretTrackingActive) return;

        LLResult result = limelight.getLatestResult();
        tagDetected = result != null
                && result.isValid()
                && result.getPipelineIndex() == LIMELIGHT_PIPELINE
                && result.getStaleness() <= TRACKING_MAX_STALENESS_MS
                && result.getFiducialResults() != null
                && !result.getFiducialResults().isEmpty();

        tagTx = tagDetected ? result.getTx() : 0;
        trackingPower = 0;
        if (tagDetected && Math.abs(tagTx) > TRACKING_DEADBAND_DEG) {
            trackingPower = Range.clip(
                    TRACKING_TURN_SIGN * TRACKING_KP * tagTx,
                    -TRACKING_MAX_POWER, TRACKING_MAX_POWER);
        }

        // Software encoder barriers (assumes positive power increases ticks).
        int ticks = turret.getCurrentPosition();
        if ((ticks >= TURRET_MAX_TICKS && trackingPower > 0)
                || (ticks <= TURRET_MIN_TICKS && trackingPower < 0)) {
            trackingPower = 0;
        }
        turret.setPower(trackingPower);
    }

    private void endTurretTracking() {
        turretTrackingActive = false;
        trackingPower = 0;
        turret.setPower(0);
        // Keep BRAKE and RUN_WITHOUT_ENCODER until the next path angle command.
    }

    // ============================================================
    // SECTION 4 - RGB SERVO CONTROL
    // ============================================================
    private Command rgbColor(double position) {
        return Command.build()
                .setStart(() -> {
                    pathRgbPosition = position;
                    if (!shooterCommanded) rgb.setPosition(pathRgbPosition);
                })
                .setDone(() -> true)
                .setEnd(endCondition -> {});
    }

    // ============================================================
    // SECTION 5 - BOTH SHOOTER MOTORS
    // ============================================================
    private void setShooterVelocity(double velocity) {
        SR.setVelocity(-velocity);
        SL.setVelocity(velocity);
    }

    // Check both motor speeds using absolute values (SR runs negative).
    private boolean isShooterReady() {
        return Math.abs(Math.abs(SR.getVelocity()) - SHOOTER_VELOCITY) <= VELOCITY_TOLERANCE
                && Math.abs(Math.abs(SL.getVelocity()) - SHOOTER_VELOCITY) <= VELOCITY_TOLERANCE;
    }

    // RED until both motors reach target, GREEN when both are ready.
    // Restore the path color whenever the shooter is commanded off.
    private void updateShooterRgb(boolean shooterOn) {
        shooterCommanded = shooterOn;
        rgb.setPosition(shooterOn
                ? (isShooterReady() ? RGB_GREEN : RGB_RED)
                : pathRgbPosition);
    }

    // ============================================================
    // SECTION 6 - NON-BLOCKING SIMULTANEOUS MECHANISM TIMER
    // -1 means disabled / no scheduled change.
    // ============================================================
    // All mechanism events are evaluated against the SAME stage timer.
    // No sleep() is used, so the follower and scheduler continue updating.
    private Command mechanismStage(String name, long durationMs,
                                   long shooterStartMs, long shooterEndMs,
                                   long intakeStart1Ms, long intakeEnd1Ms,
                                   long intakeStart2Ms, long intakeEnd2Ms,
                                   double initialStopperPosition,
                                   long stopperChangeMs,
                                   double changedStopperPosition) {
        final long[] startNanos = {0};
        return Command.build()
                .setStart(() -> {
                    currentAction = name;
                    beginTurretTracking();
                    startNanos[0] = System.nanoTime();
                    intake.setPower(0);
                    boolean shooterStartsNow = shooterStartMs == 0 && shooterEndMs > 0;
                    setShooterVelocity(shooterStartsNow ? SHOOTER_VELOCITY : 0);
                    updateShooterRgb(shooterStartsNow);
                    if (intakeStart1Ms == 0 || intakeStart2Ms == 0) {
                        intake.setPower(INTAKE_POWER);
                    }
                    if (initialStopperPosition >= 0) {
                        stopper.setPosition(initialStopperPosition);
                    }
                })
                .setDone(() -> {
                    updateTurretTracking();
                    long elapsedMs = (System.nanoTime() - startNanos[0]) / 1_000_000L;
                    boolean shooterOn = elapsedMs >= shooterStartMs && elapsedMs < shooterEndMs;
                    boolean intakeOn = (elapsedMs >= intakeStart1Ms && elapsedMs < intakeEnd1Ms)
                            || (elapsedMs >= intakeStart2Ms && elapsedMs < intakeEnd2Ms);
                    setShooterVelocity(shooterOn ? SHOOTER_VELOCITY : 0);
                    updateShooterRgb(shooterOn);
                    intake.setPower(intakeOn ? INTAKE_POWER : 0);
                    if (stopperChangeMs >= 0 && elapsedMs >= stopperChangeMs) {
                        stopper.setPosition(changedStopperPosition);
                    }
                    return elapsedMs >= durationMs;
                })
                .setEnd(endCondition -> {
                    intake.setPower(0);
                    setShooterVelocity(0);
                    updateShooterRgb(false);
                    endTurretTracking();
                    currentAction = name + " complete";
                });
    }

    // ============================================================
    // SECTION 7 - ACTIONS AFTER EACH PATH
    // All times are milliseconds. Each action runs mechanisms
    // simultaneously during the robot's stationary waiting period.
    // ============================================================

    private Command afterShoot1() {
        // Wait 3s; shooter 0-3s; intake 1.5-3s.
        return mechanismStage("Shoot1", 3000, 0, 3000,
                1500, 3000, -1, -1, -1, -1, -1);
    }

    private Command afterIntake1() {
        // Wait 3s; intake 0-3s; stopper immediately to 0.5.
        return mechanismStage("Intake1", 3000, -1, -1,
                0, 3000, -1, -1, 0.5, -1, -1);
    }

    private Command afterShoot2() {
        // Wait 3s; shooter 0-3s; intake 1.5-3s; stopper to 0.
        return mechanismStage("Shoot2", 3000, 0, 3000,
                1500, 3000, -1, -1, 0.0, -1, -1);
    }

    private Command afterShoot3() {
        // Wait 5s; shooter 0-5s; intake 0-3s and 3.5-5s.
        // Stopper immediately 0.5, then 0 after 3.5s.
        return mechanismStage("Shoot3", 5000, 0, 5000,
                0, 3000, 3500, 5000, 0.5, 3500, 0.0);
    }

    private Command afterIntake2() {
        // Wait 3s; intake 0-3s; stopper immediately 0.5.
        return mechanismStage("Intake2", 3000, -1, -1,
                0, 3000, -1, -1, 0.5, -1, -1);
    }

    private Command afterShoot4() {
        // Wait 3s; shooter 0-3s; intake 1.5-3s; stopper to 0.
        return mechanismStage("Shoot4", 3000, 0, 3000,
                1500, 3000, -1, -1, 0.0, -1, -1);
    }

    // ============================================================
    // SECTION 8 - AUTONOMOUS PATH SEQUENCE
    // RGB -> follow path -> run its timed mechanism action.
    // ============================================================
    public Command autoRoutine() {
        return sequential(
                rgbColor(0.555), turretAngle(0), follow(follower, shoot1()), afterShoot1(),
                rgbColor(0.333), follow(follower, intake1()), afterIntake1(),
                rgbColor(0.200), turretAngle(180), follow(follower, shoot2()), afterShoot2(),
                rgbColor(0.400), turretAngle(-135), follow(follower, shoot3()), afterShoot3(),
                rgbColor(0.650), follow(follower, intake2()), afterIntake2(),
                rgbColor(0.850), turretAngle(-45), follow(follower, shoot4()), afterShoot4(),
                rgbColor(0.100), turretAngle(0), follow(follower, finalPose())
        );
    }

    // ============================================================
    // SECTION 9 - INITIALIZE HARDWARE AND RUN AUTONOMOUS
    // ============================================================
    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setPower(0);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);

        // Assume turret is physically at 0 degrees during INIT.
        turret = hardwareMap.get(DcMotor.class, "turret");
        turret.setPower(0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(0);

        SR = hardwareMap.get(DcMotorEx.class, "SR");
        SL = hardwareMap.get(DcMotorEx.class, "SL");
        PIDFCoefficients pidf = new PIDFCoefficients(
                SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        for (DcMotorEx motor : new DcMotorEx[]{SR, SL}) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            motor.setVelocity(0);
        }

        rgb = hardwareMap.get(Servo.class, "rgb");
        rgb.setPosition(0);
        stopper = hardwareMap.get(Servo.class, "stopper");
        // Same initial position as the working Stopper.java class.
        stopper.setPosition(0.0);

        follower.setPose(start);
        follower.update();

        telemetry.addLine("Autonomous Path 4 Ready");
        telemetry.addLine("RGB, Intake, Shooter, Stopper and Turret Initialized");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            stopMechanisms();
            return;
        }

        limelight.start();
        schedule(autoRoutine());
        try {
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                telemetry.addData("X", follower.pose().x());
                telemetry.addData("Y", follower.pose().y());
                telemetry.addData("Heading", follower.pose().heading());
                telemetry.addData("Action", currentAction);
                telemetry.addData("Shooter Target (ticks/s)", shooterCommanded ? SHOOTER_VELOCITY : 0);
                telemetry.addData("Shooter Status", !shooterCommanded ? "OFF" : (isShooterReady() ? "GREEN - READY" : "RED - ACCELERATING"));
                telemetry.addData("SR Ready", shooterCommanded && Math.abs(Math.abs(SR.getVelocity()) - SHOOTER_VELOCITY) <= VELOCITY_TOLERANCE);
                telemetry.addData("SL Ready", shooterCommanded && Math.abs(Math.abs(SL.getVelocity()) - SHOOTER_VELOCITY) <= VELOCITY_TOLERANCE);
                telemetry.addData("SR Velocity (ticks/s)", SR.getVelocity());
                telemetry.addData("SL Velocity (ticks/s)", SL.getVelocity());
                telemetry.addData("Turret Mode", turretTrackingActive ? "APRILTAG TRACKING" : "PATH ANGLE");
                telemetry.addData("AprilTag Detected", tagDetected);
                telemetry.addData("AprilTag tx", "%.2f", tagTx);
                telemetry.addData("Turret Tracking Power", "%.2f", trackingPower);
                telemetry.addData("Turret Ticks", turret.getCurrentPosition());
                telemetry.addData("Turret Target Ticks", turretTargetTicks);
                telemetry.addData("Turret Angle (deg)", "%.1f",
                        turret.getCurrentPosition() / TURRET_TICKS_PER_DEGREE);
                telemetry.addData("Turret Target (deg)", "%.1f",
                        turretTargetTicks / TURRET_TICKS_PER_DEGREE);
                telemetry.addData("Turret At Target",
                        Math.abs(turretTargetTicks - turret.getCurrentPosition())
                                <= TURRET_TOLERANCE_TICKS);
                telemetry.addData("Intake Power", intake.getPower());
                telemetry.addData("RGB Position", rgb.getPosition());
                telemetry.addData("Stopper Position", stopper.getPosition());
                if (follower.currentPath() != null) {
                    telemetry.addData("Distance Remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path Number", follower.pathIndex());
                }
                telemetry.update();
                idle();
            }
        } finally {
            stopMechanisms();
            limelight.stop();
            follower.stop();
        }
    }

    // ============================================================
    // SECTION 10 - SAFETY STOP
    // ============================================================
    private void stopMechanisms() {
        if (turret != null) turret.setPower(0);
        turretTrackingActive = false;
        intake.setPower(0);
        if (SR != null) SR.setVelocity(0);
        if (SL != null) SL.setVelocity(0);
        shooterCommanded = false;
        if (rgb != null) rgb.setPosition(0);
        if (stopper != null) stopper.setPosition(0.0);
    }

    // ============================================================
    // SECTION 11 - PEDRO PATH FUNCTIONS (SHOOT3 ENDPOINT UPDATED)
    // ============================================================
    public Path shoot1() {
        return Paths.line(start, shoot1).constant(shoot1);
    }

    public Path intake1() {
        return Paths.line(shoot1, intake1).constant(intake1);
    }

    public Path shoot2() {
        return Paths.line(shoot2Start, shoot2).linear(shoot2Start, shoot2);
    }

    public Path shoot3() {
        return Paths.line(shoot2, shoot3).tangent();
    }

    public Path intake2() {
        return Paths.curve(shoot3, intake2Control1, intake2Control2, intake2)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.constant(intake2Segment1Heading))
                        .until(1, Interpolator.linear(intake2Segment2Start, intake2Segment2End)));
    }

    public Path shoot4() {
        return Paths.line(intake2, shoot4).reverseTangent();
    }

    public Path finalPose() {
        return Paths.curve(shoot4, finalPoseControl1, finalPose).tangent();
    }
}