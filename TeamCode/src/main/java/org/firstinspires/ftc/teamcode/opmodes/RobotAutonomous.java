package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.GoalAligner;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.vision.AprilTagLocalizer;
import org.firstinspires.ftc.teamcode.vision.LimelightAprilTagSubsystem;

/**
 * Example autonomous: drives a simple Pedro Pathing path off Pinpoint localization, correcting X/Y
 * off the goal AprilTag (AprilTagLocalizer) whenever it's visible, then turns in place to aim the
 * fixed shooter at the blue basket (GoalAligner). Replace startPose/endPose with real values.
 */
@Autonomous(name = "Robot Autonomous", group = "Competition")
public class RobotAutonomous extends LinearOpMode {

    public static final double ALIGN_TIMEOUT_SECONDS = 2.5;

    private final Pose startPose = new Pose(0, 0, 0);
    private final Pose endPose = new Pose(24, 0, 0);

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        LimelightAprilTagSubsystem limelight = new LimelightAprilTagSubsystem(hardwareMap);
        AprilTagLocalizer tagLocalizer = new AprilTagLocalizer(limelight);
        GoalAligner goalAligner = new GoalAligner(false);

        Path drivePath = line(startPose, endPose).linear(startPose, endPose);

        waitForStart();
        if (isStopRequested()) return;

        follower.follow(drivePath);
        while (opModeIsActive() && follower.isBusy()) {
            updateLocalization(follower, limelight, tagLocalizer);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("tag relocalize", tagLocalizer.getStatus());
            telemetry.update();
        }

        alignToGoal(follower, limelight, tagLocalizer, goalAligner);
        PoseStorage.pose = follower.pose();
    }

    private void updateLocalization(Follower follower, LimelightAprilTagSubsystem limelight,
                                    AprilTagLocalizer tagLocalizer) {
        follower.update();
        limelight.updateRobotYaw(Math.toDegrees(follower.pose().heading()));
        limelight.update();
        tagLocalizer.update(follower);
        PoseStorage.pose = follower.pose();
    }

    /** Holds position and turns the shooter onto the basket using Pedro's heading control. */
    private void alignToGoal(Follower follower, LimelightAprilTagSubsystem limelight,
                             AprilTagLocalizer tagLocalizer, GoalAligner goalAligner) {
        ElapsedTime timer = new ElapsedTime();
        follower.hold(goalAligner.aimPose(follower.pose()));
        while (opModeIsActive() && timer.seconds() < ALIGN_TIMEOUT_SECONDS) {
            updateLocalization(follower, limelight, tagLocalizer);
            if (goalAligner.isAligned(follower.pose())) break;
            telemetry.addData("aim error (deg)", "%.1f",
                    Math.toDegrees(goalAligner.headingError(follower.pose())));
            telemetry.update();
        }
        // Re-hold at the final aim (the pose may have been corrected while turning).
        follower.hold(goalAligner.aimPose(follower.pose()));
        follower.update();
    }
}
