
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.interpolator.Interpolator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "AutonomousPath5", group = "Autonomous")
public class AutonomousPath5 extends LinearOpMode {

    private Follower follower;

    private DcMotor intake;
    private Servo rgb;

    private static final double INTAKE_POWER = 0.7;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Original poses - unchanged
    private final Pose start = poseFactory.of(60, 134, 180);

    private final Pose shoot1 = poseFactory.of(60.1, 134, 180);

    private final Pose shoot2Start = poseFactory.of(60.1, 134, 180);
    private final Pose shoot2 = poseFactory.of(50.8103, 131.4871, 130);
    private final Pose shoot2Control1 = poseFactory.of(55.7345, 126.5719, 0);

    private final Pose intakePosition = poseFactory.of(12, 48, 180);

    private final Pose intakeControl1 = poseFactory.of(75.8882, 99.7249, 0);
    private final Pose intakeControl2 = poseFactory.of(0, 131.6234, 0);
    private final Pose intakeControl3 = poseFactory.of(43.9822, 48.4428, 0);

    private final Pose intakeSegment1Start = poseFactory.of(12, 48, 130);
    private final Pose intakeSegment1End = poseFactory.of(12, 48, 50);

    private final Pose intakeSegment2Start = poseFactory.of(12, 48, 50);
    private final Pose intakeSegment2End = poseFactory.of(12, 48, 180);

    private final Pose destination = poseFactory.of(9.3734, 116.0077, -90.0323);
    private final Pose destinationControl1 = poseFactory.of(46.6738, 58.3961, 0);
    private final Pose destinationControl2 = poseFactory.of(9.3633, 98.0562, 0);


    // RGB light command
    private Command rgbColor(double position) {
        return Command.build()
                .setStart(() -> rgb.setPosition(position))
                .setDone(() -> true)
                .setEnd(endCondition -> {});
    }


    // Wait command - motor remains OFF
    private Command waitTime(long durationMs) {

        final long[] startTime = {0};

        return Command.build()
                .setStart(() -> {
                    startTime[0] = System.nanoTime();
                    intake.setPower(0);
                })
                .setDone(() ->
                        System.nanoTime() - startTime[0]
                                >= durationMs * 1_000_000L)
                .setEnd(endCondition -> {
                    intake.setPower(0);
                });
    }


    // Reverse intake motor for a specific duration
    private Command intakeReverse(long durationMs) {

        final long[] startTime = {0};

        return Command.build()
                .setStart(() -> {
                    startTime[0] = System.nanoTime();
                    intake.setPower(-INTAKE_POWER);
                })
                .setDone(() ->
                        System.nanoTime() - startTime[0]
                                >= durationMs * 1_000_000L)
                .setEnd(endCondition -> {
                    intake.setPower(0);
                });
    }


    // Autonomous sequence
    public Command autoRoutine() {

        return sequential(

                // PATH 1 - SHOOT 1
                rgbColor(0.555),
                follow(follower, shoot1()),

                // Wait 5 seconds after Shoot 1
                waitTime(5000),

                // Reverse intake for 2 seconds
                intakeReverse(2000),


                // PATH 2 - SHOOT 2
                rgbColor(0.200),
                follow(follower, shoot2()),

                // Reverse intake for 4 seconds
                intakeReverse(4000),


                // PATH 3 - INTAKE
                rgbColor(0.650),
                follow(follower, intake()),

                // Reverse intake for 2 seconds
                intakeReverse(2000),


                // PATH 4 - DESTINATION
                rgbColor(0.100),
                follow(follower, destination())
        );
    }


    @Override
    public void runOpMode() {

        // Hardware initialization
        intake = hardwareMap.get(DcMotor.class, "intake");
        rgb = hardwareMap.get(Servo.class, "rgb");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0);

        rgb.setPosition(0);

        // PedroPathing initialization
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        follower.setPose(start);
        follower.update();

        telemetry.addLine("Autonomous Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();
            Scheduler.execute();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());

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
    }


    // PATH 1 - SHOOT 1
    public Path shoot1() {
        return Paths.line(start, shoot1).constant(shoot1);
    }


    // PATH 2 - SHOOT 2
    public Path shoot2() {
        return Paths.curve(
                shoot2Start,
                shoot2Control1,
                shoot2
        ).linear(shoot2Start, shoot2);
    }


    // PATH 3 - INTAKE
    public Path intake() {

        return Paths.curve(
                shoot2,
                intakeControl1,
                intakeControl2,
                intakeControl3,
                intakePosition
        ).heading(
                Interpolator.piecewise()
                        .until(
                                0.25,
                                Interpolator.linear(
                                        intakeSegment1Start,
                                        intakeSegment1End
                                )
                        )
                        .until(
                                1,
                                Interpolator.linear(
                                        intakeSegment2Start,
                                        intakeSegment2End
                                )
                        )
        );
    }


    // PATH 4 - DESTINATION
    public Path destination() {

        return Paths.curve(
                intakePosition,
                destinationControl1,
                destinationControl2,
                destination
        ).reverseTangent();
    }
}
