package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

/**
 * Paths from the Pedro Pathing Visualizer (https://visualizer.pedropathing.com), driven one after
 * another. Field coordinates are 0..144 inches, headings in degrees. Place the robot at START
 * before pressing INIT.
 *
 * When pasting a new visualizer export, copy only its poses and path methods in here: its
 * "Paths" class name clashes with Pedro's own Paths class and breaks the build.
 */
@Autonomous(name = "Blue Corner", group = "Competition")
public class BlueCorner extends LinearOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(132.75, 10.75, 180);
    private final Pose point1 = poseFactory.of(129.75, 10.75, 180);
    private final Pose point2 = poseFactory.of(129.75, 18.75, 180);

    private Follower follower;

    private Path path1() {
        return line(start, point1).constant(point1);
    }

    private Path path2() {
        return line(point1, point2).constant(point2);
    }

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        waitForStart();
        if (isStopRequested()) return;

        runPath(path1());
        // Add mechanism actions between paths here, e.g. spin up the shooter and feed.
        runPath(path2());

        follower.stop();
        follower.update();
        PoseStorage.pose = follower.pose();
    }

    /** Follows a path and blocks until the robot reaches its end. */
    private void runPath(Path path) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            PoseStorage.pose = follower.pose();
            telemetry.addData("x", "%.1f", follower.pose().x());
            telemetry.addData("y", "%.1f", follower.pose().y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("completion", "%.2f", follower.completion());
            telemetry.update();
        }
    }
}
