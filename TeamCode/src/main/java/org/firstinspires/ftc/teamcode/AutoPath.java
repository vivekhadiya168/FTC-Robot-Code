
package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "AutoPath_24_Inches", group = "Autonomous")

public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Starting position: X=0, Y=0, Heading=90 degrees
    private final Pose startPose = poseFactory.of(0, 0, 90);

    // Destination: 24 inches forward
    private final Pose endPose = poseFactory.of(0, 24, 90);

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        follower.setPose(startPose);
        follower.update();

        telemetry.addLine("Robot Ready");
        telemetry.addData("Start X", startPose.x());
        telemetry.addData("Start Y", startPose.y());
        telemetry.addData("Start Heading", startPose.heading());
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();
            Scheduler.execute();

            telemetry.addData("Current X", follower.pose().x());
            telemetry.addData("Current Y", follower.pose().y());
            telemetry.addData("Current Heading", follower.pose().heading());

            telemetry.addData("Target X", endPose.x());
            telemetry.addData("Target Y", endPose.y());
            telemetry.addData("Target Heading", endPose.heading());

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
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, path1())
        );
    }

    private Path path1() {

        return line(startPose, endPose)
                .linear(startPose,endPose);
    }
}
