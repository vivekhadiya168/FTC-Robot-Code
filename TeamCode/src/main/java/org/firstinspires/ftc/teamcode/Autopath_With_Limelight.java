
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

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "Autopath_With_Limelight", group = "Autonomous")

public class Autopath_With_Limelight extends LinearOpMode {

    private Follower follower;

    private DcMotor intake;
    private Servo rgb;
    private Limelight3A limelight;

    private static final double INTAKE_POWER = 0.7;
    private static final int PIPELINE = 0;

    private boolean aprilTagDetected = false;
    private int detectedTagId = -1;

    // Separate detection result for alternate shoot4
    private boolean shoot4AprilTagDetected = false;
    private int shoot4DetectedTagId = -1;

    private final PoseFactory poseFactory = PoseFactory.degrees();


    // =====================================================
    // ORIGINAL ROUTE
    // =====================================================

    private final Pose start =
            poseFactory.of(60, 10, 90);

    private final Pose shoot1 =
            poseFactory.of(60.1, 10, 90);

    private final Pose intake1 =
            poseFactory.of(12, 10, 180);

    private final Pose shoot2 =
            poseFactory.of(60, 108, -81.2587);

    private final Pose shoot2Control1 =
            poseFactory.of(74.5954, 13.0758, 0);

    private final Pose shoot3 =
            poseFactory.of(48, 132, 90);

    private final Pose shoot3Control1 =
            poseFactory.of(48, 120, 0);

    private final Pose intake3 =
            poseFactory.of(12, 48, 180);

    private final Pose intake3Control1 =
            poseFactory.of(9.8162, 113.725, 0);

    private final Pose intake3Control2 =
            poseFactory.of(55.2434, 46.8605, 0);

    private final Pose intake3Segment1Heading =
            poseFactory.of(12, 48, 90);

    private final Pose intake3Segment2Start =
            poseFactory.of(12, 48, 90);

    private final Pose intake3Segment2End =
            poseFactory.of(12, 48, 180);

    private final Pose normalShoot4 =
            poseFactory.of(60, 36, 165.9638);

    private final Pose normalFinalPose =
            poseFactory.of(8, 96, 92.5096);

    private final Pose normalFinalPoseControl1 =
            poseFactory.of(10.3493, 42.3974, 0);


    // =====================================================
    // ALTERNATE ROUTE
    // =====================================================

    private final Pose alternateShoot2 =
            poseFactory.of(60, 36, 180);

    // Updated shoot3 coordinates from your AutoPath code
    private final Pose alternateShoot3 =
            poseFactory.of(48, 132, 90);

    private final Pose alternateShoot3Control1 =
            poseFactory.of(67.0059, 81.9882, 0);

    private final Pose alternateShoot4Control1 =
            poseFactory.of(55.24, 46.86, 0);

    private final Pose alternateShoot4Control2 =
            poseFactory.of(9.82, 113.73, 0);

    private final Pose alternateShoot4Segment1Start =
            poseFactory.of(48, 132, 180);

    private final Pose alternateShoot4Segment1End =
            poseFactory.of(48, 132, 90);

    private final Pose alternateShoot4Segment2Heading =
            poseFactory.of(48, 132, 90);


    // Existing direct final route when tag is detected during shoot4
    private final Pose alternateFinalPose =
            poseFactory.of(7.7911, 98.5063, 90);

    private final Pose alternateFinalPoseControl1 =
            poseFactory.of(40.5916, 98.5381, 0);


    // New shoot5 route when no tag is detected during shoot4
    private final Pose alternateShoot5 =
            poseFactory.of(60, 36, 90);

    private final Pose alternateShoot5Control1 =
            poseFactory.of(67.5983, 79.1397, 0);

    private final Pose alternateShoot5FinalPose =
            poseFactory.of(7.7911, 98.5063, 90);

    private final Pose alternateShoot5FinalControl1 =
            poseFactory.of(7.426, 38.014, 0);


    // =====================================================
    // RGB COMMAND
    // =====================================================

    private Command rgbColor(double position) {

        return Command.build()
                .setStart(() -> rgb.setPosition(position))
                .setDone(() -> true)
                .setEnd(endCondition -> {});
    }


    // =====================================================
    // INTAKE MOTOR - REVERSE
    // =====================================================

    private Command intakePause(long durationMs) {

        final long[] startTime = {0};

        return Command.build()
                .setStart(() -> {
                    startTime[0] = System.nanoTime();
                    intake.setPower(-INTAKE_POWER);
                })

                .setDone(() ->
                        (System.nanoTime() - startTime[0])
                                >= durationMs * 1_000_000L
                )

                .setEnd(endCondition -> intake.setPower(0));
    }


    // =====================================================
    // LIMELIGHT APRILTAG DETECTION
    // =====================================================

    private int getDetectedAprilTagId() {

        LLResult result = limelight.getLatestResult();

        if (result != null
                && result.isValid()
                && result.getStaleness() < 250
                && result.getPipelineIndex() == PIPELINE) {

            List<LLResultTypes.FiducialResult> tags =
                    result.getFiducialResults();

            if (tags != null && !tags.isEmpty()) {
                return tags.get(0).getFiducialId();
            }
        }

        return -1;
    }


    // =====================================================
    // SHOOT2 WITH TWO ROUTES
    // =====================================================

    private Command shoot2WithLimelight() {

        /*
         * ORIGINAL ROUTE STATES:
         *
         * 0  = Original shoot2 + AprilTag detection
         * 20 = Original shoot2 motor 2 seconds
         * 21 = Original shoot3
         * 22 = Original shoot3 motor 4 seconds
         * 23 = Original intake3
         * 24 = Original intake3 motor 2 seconds
         * 25 = Original shoot4
         * 26 = Original shoot4 motor 2 seconds
         * 27 = Original final
         *
         * ALTERNATE ROUTE STATES:
         *
         * 1  = Alternate shoot2
         * 2  = Alternate shoot2 motor 2 seconds
         * 3  = Alternate shoot3
         * 4  = Alternate shoot3 motor 2 seconds
         * 5  = Alternate intake3
         * 6  = Alternate intake3 motor 2 seconds
         * 7  = Alternate shoot4
         *
         * If tag detected during alternate shoot4:
         * 8  = Shoot4 motor 2 seconds
         * 9  = Existing alternate final path
         *
         * If no tag detected during alternate shoot4:
         * 11 = New alternate shoot5
         * 12 = Shoot5 motor 2 seconds
         * 13 = New alternate final path
         *
         * 19 = Completed
         */

        final int[] state = {0};
        final long[] motorStartTime = {0};

        return Command.build()

                .setStart(() -> {

                    aprilTagDetected = false;
                    detectedTagId = -1;

                    shoot4AprilTagDetected = false;
                    shoot4DetectedTagId = -1;

                    intake.setPower(0);

                    // Start original shoot2
                    follower.follow(shoot2());
                })


                .setDone(() -> {

                    // =====================================
                    // STATE 0 - ORIGINAL SHOOT2
                    // =====================================

                    if (state[0] == 0) {

                        int tagId = getDetectedAprilTagId();

                        if (tagId >= 0) {

                            aprilTagDetected = true;
                            detectedTagId = tagId;

                            // Stop original route immediately
                            follower.stop();

                            // Alternate shoot2 RGB
                            rgb.setPosition(0.050);

                            // Start alternate route from current pose
                            Path alternateStartPath = Paths.line(
                                    follower.pose(),
                                    alternateShoot2
                            ).constant(alternateShoot2);

                            follower.follow(alternateStartPath);

                            state[0] = 1;
                        }

                        else if (!follower.isBusy()) {

                            // Original shoot2 completed
                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 20;
                        }
                    }


                    // =====================================
                    // ALTERNATE ROUTE
                    // =====================================

                    // STATE 1 - ALTERNATE SHOOT2
                    else if (state[0] == 1) {

                        if (!follower.isBusy()) {

                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 2;
                        }
                    }


                    // STATE 2 - SHOOT2 MOTOR 2 SECONDS
                    else if (state[0] == 2) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            // Alternate shoot3 RGB
                            rgb.setPosition(0.250);

                            follower.follow(alternateShoot3());

                            state[0] = 3;
                        }
                    }


                    // STATE 3 - ALTERNATE SHOOT3
                    else if (state[0] == 3) {

                        if (!follower.isBusy()) {

                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 4;
                        }
                    }


                    // STATE 4 - SHOOT3 MOTOR 2 SECONDS
                    else if (state[0] == 4) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            // Intake3 RGB
                            rgb.setPosition(0.350);

                            follower.follow(intake3());

                            state[0] = 5;
                        }
                    }


                    // STATE 5 - ALTERNATE INTAKE3
                    else if (state[0] == 5) {

                        if (!follower.isBusy()) {

                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 6;
                        }
                    }


                    // STATE 6 - INTAKE3 MOTOR 2 SECONDS
                    else if (state[0] == 6) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            // Alternate shoot4 RGB
                            rgb.setPosition(0.450);

                            // Reset shoot4 detection before starting path
                            shoot4AprilTagDetected = false;
                            shoot4DetectedTagId = -1;

                            follower.follow(alternateShoot4());

                            state[0] = 7;
                        }
                    }


                    // =====================================
                    // STATE 7 - ALTERNATE SHOOT4
                    // Check Limelight while path is running
                    // =====================================

                    else if (state[0] == 7) {

                        // Check for any AprilTag during shoot4
                        int tagId = getDetectedAprilTagId();

                        if (tagId >= 0) {

                            shoot4AprilTagDetected = true;
                            shoot4DetectedTagId = tagId;
                        }

                        // Do not interrupt shoot4
                        if (!follower.isBusy()) {

                            if (shoot4AprilTagDetected) {

                                // Tag detected:
                                // Run motor for 2 seconds after shoot4
                                motorStartTime[0] = System.nanoTime();
                                intake.setPower(-INTAKE_POWER);

                                state[0] = 8;
                            }

                            else {

                                // No tag detected:
                                // Skip motor after shoot4
                                intake.setPower(0);

                                // New shoot5 RGB
                                rgb.setPosition(0.750);

                                follower.follow(alternateShoot5());

                                state[0] = 11;
                            }
                        }
                    }


                    // =====================================
                    // TAG DETECTED DURING SHOOT4
                    // =====================================

                    // STATE 8 - SHOOT4 MOTOR 2 SECONDS
                    else if (state[0] == 8) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            // Existing alternate final RGB
                            rgb.setPosition(0.950);

                            follower.follow(alternateFinalPose());

                            state[0] = 9;
                        }
                    }


                    // STATE 9 - EXISTING ALTERNATE FINAL
                    else if (state[0] == 9) {

                        if (!follower.isBusy()) {
                            state[0] = 19;
                        }
                    }


                    // =====================================
                    // NO TAG DETECTED DURING SHOOT4
                    // =====================================

                    // STATE 11 - NEW SHOOT5
                    else if (state[0] == 11) {

                        if (!follower.isBusy()) {

                            // Run motor for 2 seconds after shoot5
                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 12;
                        }
                    }


                    // STATE 12 - SHOOT5 MOTOR 2 SECONDS
                    else if (state[0] == 12) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            // New final RGB
                            rgb.setPosition(0.950);

                            follower.follow(alternateShoot5FinalPose());

                            state[0] = 13;
                        }
                    }


                    // STATE 13 - NEW FINAL PATH
                    else if (state[0] == 13) {

                        if (!follower.isBusy()) {
                            state[0] = 19;
                        }
                    }


                    // =====================================
                    // ORIGINAL ROUTE
                    // =====================================

                    // STATE 20 - ORIGINAL SHOOT2 MOTOR
                    else if (state[0] == 20) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            rgb.setPosition(0.400);

                            follower.follow(shoot3());

                            state[0] = 21;
                        }
                    }


                    // STATE 21 - ORIGINAL SHOOT3
                    else if (state[0] == 21) {

                        if (!follower.isBusy()) {

                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 22;
                        }
                    }


                    // STATE 22 - ORIGINAL SHOOT3 MOTOR 4 SECONDS
                    else if (state[0] == 22) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 4_000_000_000L) {

                            intake.setPower(0);

                            rgb.setPosition(0.650);

                            follower.follow(intake3());

                            state[0] = 23;
                        }
                    }


                    // STATE 23 - ORIGINAL INTAKE3
                    else if (state[0] == 23) {

                        if (!follower.isBusy()) {

                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 24;
                        }
                    }


                    // STATE 24 - ORIGINAL INTAKE3 MOTOR
                    else if (state[0] == 24) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            rgb.setPosition(0.850);

                            follower.follow(shoot4());

                            state[0] = 25;
                        }
                    }


                    // STATE 25 - ORIGINAL SHOOT4
                    else if (state[0] == 25) {

                        if (!follower.isBusy()) {

                            motorStartTime[0] = System.nanoTime();
                            intake.setPower(-INTAKE_POWER);

                            state[0] = 26;
                        }
                    }


                    // STATE 26 - ORIGINAL SHOOT4 MOTOR
                    else if (state[0] == 26) {

                        if (System.nanoTime() - motorStartTime[0]
                                >= 2_000_000_000L) {

                            intake.setPower(0);

                            rgb.setPosition(0.100);

                            follower.follow(finalPose());

                            state[0] = 27;
                        }
                    }


                    // STATE 27 - ORIGINAL FINAL
                    else if (state[0] == 27) {

                        if (!follower.isBusy()) {
                            state[0] = 19;
                        }
                    }


                    return state[0] == 19;
                })


                .setEnd(endCondition -> {
                    intake.setPower(0);
                });
    }


    // =====================================================
    // AUTONOMOUS ROUTINE
    // =====================================================

    public Command autoRoutine() {

        return sequential(

                // PATH 1 - SHOOT1
                rgbColor(0.555),
                follow(follower, shoot1()),
                intakePause(2000),

                // PATH 2 - INTAKE1
                rgbColor(0.333),
                follow(follower, intake1()),
                intakePause(2000),

                // PATH 3 - SHOOT2
                // Limelight selects original or alternate route
                rgbColor(0.200),
                shoot2WithLimelight()
        );
    }


    // =====================================================
    // RUN OPMODE
    // =====================================================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);


        // Initialize intake
        intake = hardwareMap.get(DcMotor.class, "intake");

        intake.setPower(0);

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );


        // Initialize RGB
        rgb = hardwareMap.get(Servo.class, "rgb");

        rgb.setPosition(0);


        // Initialize Limelight
        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();


        // Initialize follower
        follower.setPose(start);
        follower.update();


        telemetry.addLine("Autonomous Ready");
        telemetry.addLine("Limelight Initialized");
        telemetry.addLine("AprilTag Family: 16h5");
        telemetry.addData("Pipeline", PIPELINE);
        telemetry.update();


        waitForStart();


        if (isStopRequested()) {

            intake.setPower(0);
            rgb.setPosition(0);
            limelight.stop();

            return;
        }


        schedule(autoRoutine());


        // Main autonomous loop
        while (opModeIsActive()) {

            follower.update();
            Scheduler.execute();


            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());

            telemetry.addData("Intake Power", intake.getPower());
            telemetry.addData("RGB Position", rgb.getPosition());

            telemetry.addData(
                    "AprilTag Detected During Shoot2",
                    aprilTagDetected
            );

            telemetry.addData(
                    "Shoot2 Detected Tag ID",
                    detectedTagId
            );

            telemetry.addData(
                    "AprilTag Detected During Alternate Shoot4",
                    shoot4AprilTagDetected
            );

            telemetry.addData(
                    "Shoot4 Detected Tag ID",
                    shoot4DetectedTagId
            );

            telemetry.addData(
                    "Selected Route",
                    aprilTagDetected
                            ? "ALTERNATE ROUTE"
                            : "ORIGINAL ROUTE"
            );

            telemetry.addData(
                    "Shoot4 Decision",
                    shoot4AprilTagDetected
                            ? "EXISTING FINAL PATH"
                            : "SHOOT5 THEN NEW FINAL"
            );


            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Distance Remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path Number",
                        follower.pathIndex()
                );
            }


            telemetry.update();
        }


        // Safety stop
        intake.setPower(0);
        rgb.setPosition(0);

        follower.stop();
        limelight.stop();
    }


    // =====================================================
    // ORIGINAL PATH FUNCTIONS
    // =====================================================

    public Path shoot1() {

        return Paths.line(
                start,
                shoot1
        ).constant(shoot1);
    }


    public Path intake1() {

        return Paths.line(
                shoot1,
                intake1
        ).constant(intake1);
    }


    public Path shoot2() {

        return Paths.curve(
                intake1,
                shoot2Control1,
                shoot2
        ).reverseTangent();
    }


    public Path shoot3() {

        return Paths.curve(
                shoot2,
                shoot3Control1,
                shoot3
        ).constant(shoot3);
    }


    public Path intake3() {

        return Paths.curve(
                shoot3,
                intake3Control1,
                intake3Control2,
                intake3
        ).heading(
                Interpolator.piecewise()
                        .until(
                                0.2,
                                Interpolator.constant(
                                        intake3Segment1Heading
                                )
                        )
                        .until(
                                1,
                                Interpolator.linear(
                                        intake3Segment2Start,
                                        intake3Segment2End
                                )
                        )
        );
    }


    public Path shoot4() {

        return Paths.line(
                intake3,
                normalShoot4
        ).reverseTangent();
    }


    public Path finalPose() {

        return Paths.curve(
                normalShoot4,
                normalFinalPoseControl1,
                normalFinalPose
        ).tangent();
    }


    // =====================================================
    // ALTERNATE PATH FUNCTIONS
    // =====================================================

    // Direct curve from alternate shoot2 to alternate shoot3
    // shoot3Position has been removed

    public Path alternateShoot3() {

        return Paths.curve(
                alternateShoot2,
                alternateShoot3Control1,
                alternateShoot3
        ).constant(alternateShoot3);
    }


    // Alternate shoot4
    public Path alternateShoot4() {

        return Paths.curve(
                intake3,
                alternateShoot4Control1,
                alternateShoot4Control2,
                alternateShoot3
        ).heading(
                Interpolator.piecewise()
                        .until(
                                0.8,
                                Interpolator.linear(
                                        alternateShoot4Segment1Start,
                                        alternateShoot4Segment1End
                                )
                        )
                        .until(
                                1,
                                Interpolator.constant(
                                        alternateShoot4Segment2Heading
                                )
                        )
        );
    }


    // Existing direct final path when AprilTag is detected during shoot4
    public Path alternateFinalPose() {

        return Paths.curve(
                alternateShoot3,
                alternateFinalPoseControl1,
                alternateFinalPose
        ).tangent();
    }


    // New shoot5 path when no AprilTag is detected during shoot4
    public Path alternateShoot5() {

        return Paths.curve(
                alternateShoot3,
                alternateShoot5Control1,
                alternateShoot5
        ).constant(alternateShoot5);
    }


    // New final path after shoot5
    public Path alternateShoot5FinalPose() {

        return Paths.curve(
                alternateShoot5,
                alternateShoot5FinalControl1,
                alternateShoot5FinalPose
        ).tangent();
    }
}
