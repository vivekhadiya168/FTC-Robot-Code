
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

@Autonomous(name = "path1_flower", group = "Autonomous")

public class AutonomousPath1 extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private Servo rgb;

    private static final double INTAKE_POWER = 0.7;
    private static final long INTAKE_TIME = 2000;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60, 12, 90);
    private final Pose shoot1 = poseFactory.of(60, 36, 90);

    private final Pose intake1 = poseFactory.of(12, 48, 180);
    private final Pose intake1Control1 = poseFactory.of(32.4362, 48, 0);

    private final Pose reverse = poseFactory.of(60, 36, 165.9638);

    private final Pose shoot2position = poseFactory.of(60, 108, 90);
    private final Pose shoot2 = poseFactory.of(60.1, 108, 270);

    private final Pose intake2 = poseFactory.of(48, 132, 90);
    private final Pose intake2Control1 = poseFactory.of(48, 120, 0);

    private final Pose shoot3position = poseFactory.of(60, 108, 90);
    private final Pose shoot3 = poseFactory.of(60.1, 108, 270);

    private final Pose finalposition = poseFactory.of(12, 108, 270);


    // RGB light command
    private Command rgbColor(double position) {
        return Command.build()
                .setStart(() -> rgb.setPosition(position))
                .setDone(() -> true)
                .setEnd(endCondition -> {});
    }


    // Intake motor runs for 2 seconds and then stops
    private Command intakePause() {

        final long[] startTime = {0};

        return Command.build()

                .setStart(() -> {
                    startTime[0] = System.nanoTime();
                    intake.setPower(INTAKE_POWER);
                })

                .setDone(() ->
                        (System.nanoTime() - startTime[0])
                                >= INTAKE_TIME * 1_000_000L
                )

                .setEnd(endCondition -> intake.setPower(0));
    }


    // Autonomous routine
    public Command autoRoutine() {

        return sequential(

                rgbColor(0.555),
                follow(follower, shoot1()),
                intakePause(),

                rgbColor(0.333),
                follow(follower, intake1()),
                intakePause(),

                rgbColor(0.200),
                follow(follower, reverse()),

                rgbColor(0.400),
                follow(follower, shoot2position()),

                rgbColor(0.650),
                follow(follower, shoot2()),
                intakePause(),

                rgbColor(0.750),
                follow(follower, intake2()),
                intakePause(),

                rgbColor(0.650),
                follow(follower, shoot3position()),

                rgbColor(0.400),
                follow(follower, shoot3()),
                intakePause(),

                rgbColor(0.200),
                follow(follower, finalposition()),
                rgbColor(0.200)

        );
    }


    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        // Initialize intake motor
        intake = hardwareMap.get(DcMotor.class, "intake");

        intake.setPower(0);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize RGB indicator
        rgb = hardwareMap.get(Servo.class, "rgb");
        rgb.setPosition(0);

        follower.setPose(start);
        follower.update();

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

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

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

        // Safety stop
        intake.setPower(0);
        rgb.setPosition(0);
    }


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
        return Paths.line(intake1, reverse).reverseTangent();
    }

    // Path 4
    public Path shoot2position() {
        return Paths.line(reverse, shoot2position).tangent();
    }

    // Path 5
    public Path shoot2() {
        return Paths.line(shoot2position, shoot2).constant(shoot2);
    }

    // Path 6
    public Path intake2() {
        return Paths.curve(shoot2, intake2Control1, intake2).tangent();
    }

    // Path 7
    public Path shoot3position() {
        return Paths.line(intake2, shoot3position).constant(shoot3position);
    }

    // Path 8
    public Path shoot3() {
        return Paths.line(shoot3position, shoot3).constant(shoot3);
    }

    // Path 9
    public Path finalposition() {
        return Paths.line(shoot3, finalposition).constant(finalposition);
    }
}
