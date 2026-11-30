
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
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Path3_2.5_hive", group = "Autonomous")

public class AutonomousPath3 extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private Servo rgb;

    private static final double INTAKE_POWER = 0.7;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // POSES
    private final Pose start = poseFactory.of(60, 10, 90);
    private final Pose shoot1 = poseFactory.of(60.1, 10, 90);

    private final Pose intake1 = poseFactory.of(12, 10, 180);

    private final Pose shoot2 = poseFactory.of(60, 108, -81.2587);
    private final Pose shoot2Control1 = poseFactory.of(74.5954, 13.0758, 0);

    private final Pose shoot3 = poseFactory.of(48, 132, 90);
    private final Pose shoot3Control1 = poseFactory.of(48, 120, 0);

    private final Pose intake3 = poseFactory.of(12, 48, 180);
    private final Pose intake3Control1 = poseFactory.of(9.8162, 113.725, 0);
    private final Pose intake3Control2 = poseFactory.of(55.2434, 46.8605, 0);

    private final Pose intake3Segment1Heading = poseFactory.of(12, 48, 90);
    private final Pose intake3Segment2Start = poseFactory.of(12, 48, 90);
    private final Pose intake3Segment2End = poseFactory.of(12, 48, 180);

    private final Pose shoot4 = poseFactory.of(60, 36, 165.9638);

    private final Pose finalPose = poseFactory.of(8, 96, 92.5096);
    private final Pose finalPoseControl1 = poseFactory.of(10.3493, 42.3974, 0);


    // RGB COMMAND
    private Command rgbColor(double position) {

        return Command.build()
                .setStart(() -> rgb.setPosition(position))
                .setDone(() -> true)
                .setEnd(endCondition -> {});
    }


    // INTAKE MOTOR RUN FOR SPECIFIED TIME
// INTAKE MOTOR RUN IN REVERSE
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


    // AUTONOMOUS ROUTINE
    public Command autoRoutine() {

        return sequential(

                // PATH 1 - SHOOT 1
                rgbColor(0.555),
                follow(follower, shoot1()),
                intakePause(2000),

                // PATH 2 - INTAKE 1
                rgbColor(0.333),
                follow(follower, intake1()),
                intakePause(2000),

                // PATH 3 - SHOOT 2
                rgbColor(0.200),
                follow(follower, shoot2()),
                intakePause(2000),

                // PATH 4 - SHOOT 3
                rgbColor(0.400),
                follow(follower, shoot3()),
                intakePause(4000),

                // PATH 5 - INTAKE 3
                rgbColor(0.650),
                follow(follower, intake3()),
                intakePause(2000),

                // PATH 6 - SHOOT 4
                rgbColor(0.850),
                follow(follower, shoot4()),
                intakePause(2000),

                // PATH 7 - FINAL POSITION
                rgbColor(0.100),
                follow(follower, finalPose())

        );
    }


    // RUN OPMODE
    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        // Initialize intake motor
        intake = hardwareMap.get(DcMotor.class, "intake");

        intake.setPower(0);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize RGB
        rgb = hardwareMap.get(Servo.class, "rgb");
        rgb.setPosition(0);

        follower.setPose(start);
        follower.update();

        telemetry.addLine("AutoPath3 Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            intake.setPower(0);
            rgb.setPosition(0);
            return;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();
            Scheduler.execute();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());

            telemetry.addData("Intake Power", intake.getPower());
            telemetry.addData("RGB Position", rgb.getPosition());

            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Current path distance remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path number",
                        follower.pathIndex()
                );
            }

            telemetry.update();
        }

        // SAFETY STOP
        intake.setPower(0);
        rgb.setPosition(0);
    }


    // PATH FUNCTIONS

    public Path shoot1() {
        return Paths.line(start, shoot1).constant(shoot1);
    }

    public Path intake1() {
        return Paths.line(shoot1, intake1).constant(intake1);
    }

    public Path shoot2() {
        return Paths.curve(intake1, shoot2Control1, shoot2).reverseTangent();
    }

    public Path shoot3() {
        return Paths.curve(shoot2, shoot3Control1, shoot3).constant(shoot3);
    }

    public Path intake3() {
        return Paths.curve(
                shoot3,
                intake3Control1,
                intake3Control2,
                intake3
        ).heading(
                Interpolator.piecewise()
                        .until(0.2, Interpolator.constant(intake3Segment1Heading))
                        .until(1, Interpolator.linear(
                                intake3Segment2Start,
                                intake3Segment2End
                        ))
        );
    }

    public Path shoot4() {
        return Paths.line(intake3, shoot4).reverseTangent();
    }

    public Path finalPose() {
        return Paths.curve(shoot4, finalPoseControl1, finalPose).tangent();
    }
}
