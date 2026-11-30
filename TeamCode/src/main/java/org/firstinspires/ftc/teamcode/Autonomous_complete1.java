
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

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

@Autonomous(name = "Autonomous_allince", group = "Autonomous")

public class Autonomous_complete1 extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private Servo rgb;

    private static final double INTAKE_POWER = 0.7;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // POSES
    private final Pose start = poseFactory.of(60, 12, 90);
    private final Pose shoot1 = poseFactory.of(60, 36, 90);

    private final Pose intake1 = poseFactory.of(8.2406, 9.1528, -89.9608);
    private final Pose intake1Control1 = poseFactory.of(8.2088, 55.5188, 0);

    private final Pose reverse = poseFactory.of(60, 36, 270);

    private final Pose shoot2 = poseFactory.of(60.1, 36, 90);

    private final Pose intake2 = poseFactory.of(12, 48, 180);
    private final Pose intake2Control1 = poseFactory.of(32.44, 48, 0);

    private final Pose reverse_2 = poseFactory.of(60, 36, 180);

    private final Pose shoot3 = poseFactory.of(60.1, 36, 90);

    private final Pose finalPose = poseFactory.of(9.076, 100.1712, 87.7787);
    private final Pose finalPoseControl1 = poseFactory.of(6.7109, 39.1941, 0);


    // RGB COMMAND
    private Command rgbColor(double position) {

        return Command.build()
                .setStart(() -> rgb.setPosition(position))
                .setDone(() -> true)
                .setEnd(endCondition -> {});
    }


    // INTAKE MOTOR RUN FOR SPECIFIED TIME
    private Command intakePause(long durationMs) {

        final long[] startTime = {0};

        return Command.build()

                .setStart(() -> {
                    startTime[0] = System.nanoTime();
                    intake.setPower(INTAKE_POWER);
                })

                .setDone(() ->
                        (System.nanoTime() - startTime[0])
                                >= durationMs * 1_000_000L
                )

                .setEnd(endCondition -> intake.setPower(0));
    }


    // ROBOT WAIT WITHOUT MOTOR MOVEMENT
    private Command robotWait(long durationMs) {

        final long[] startTime = {0};

        return Command.build()

                .setStart(() -> {
                    startTime[0] = System.nanoTime();
                    intake.setPower(0);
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

                // PATH 3 - REVERSE
                rgbColor(0.200),
                follow(follower, reverse()),
                robotWait(4000),

                // PATH 4 - SHOOT 2
                rgbColor(0.400),
                follow(follower, shoot2()),
                intakePause(2000),

                // PATH 5 - INTAKE 2
                rgbColor(0.650),
                follow(follower, intake2()),
                intakePause(2000),

                // PATH 6 - REVERSE 2
                rgbColor(0.850),
                follow(follower, reverse_2()),

                // PATH 7 - SHOOT 3
                rgbColor(0.950),
                follow(follower, shoot3()),
                intakePause(2000),

                // PATH 8 - FINAL POSITION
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

        telemetry.addLine("Autonomous_complete1 Ready");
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

    // Path 1
    public Path shoot1() {
        return Paths.line(start, shoot1).tangent();
    }

    // Path 2
    public Path intake1() {
        return Paths.curve(shoot1, intake1Control1, intake1).tangent();
    }

    // Path 3
    public Path reverse() {
        return Paths.line(intake1, reverse).constant(reverse);
    }

    // Path 4
    public Path shoot2() {
        return Paths.line(reverse, shoot2).constant(shoot2);
    }

    // Path 5
    public Path intake2() {
        return Paths.curve(shoot2, intake2Control1, intake2).tangent();
    }

    // Path 6
    public Path reverse_2() {
        return Paths.line(intake2, reverse_2).constant(reverse_2);
    }

    // Path 7
    public Path shoot3() {
        return Paths.line(reverse_2, shoot3).constant(shoot3);
    }

    // Path 8
    public Path finalPose() {
        return Paths.curve(shoot3, finalPoseControl1, finalPose).tangent();
    }
}
