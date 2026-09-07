package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.vision.LimelightAprilTagSubsystem;

/**
 * Example autonomous: drives a simple Pedro Pathing path off Pinpoint localization, then uses
 * the Limelight to verify/align on an AprilTag before finishing. Replace startPose/endPose and
 * TARGET_TAG_ID with real values for your field setup.
 */
@Autonomous(name = "Robot Autonomous", group = "Competition")
public class RobotAutonomous extends LinearOpMode {

    public static final int TARGET_TAG_ID = 20;
    public static final double AIM_KP = 0.025;
    public static final double AIM_TOLERANCE_DEGREES = 1.0;
    public static final double ALIGN_TIMEOUT_SECONDS = 2.5;

    private final Pose startPose = new Pose(0, 0, 0);
    private final Pose endPose = new Pose(24, 0, 0);

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        LimelightAprilTagSubsystem limelight = new LimelightAprilTagSubsystem(hardwareMap);

        PathChain drivePath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, endPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), endPose.getHeading())
                .build();

        waitForStart();
        if (isStopRequested()) return;

        follower.followPath(drivePath);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();

            // Relocalize off the AprilTag whenever one is visible, fusing it with the Pinpoint
            // pose Pedro is already tracking. See LimelightAprilTagSubsystem.getFieldPoseMT2().
            limelight.updateRobotYaw(Math.toDegrees(follower.getHeading()));
            limelight.update();
            Pose visionPose = limelight.getFieldPoseMT2();
            if (visionPose != null) {
                follower.setPose(visionPose);
            }

            telemetry.addData("x", follower.getPose().getX());
            telemetry.addData("y", follower.getPose().getY());
            telemetry.update();
        }

        alignToTag(follower, limelight);
    }

    /** Spins in place to center TARGET_TAG_ID using the Limelight, then stops. */
    private void alignToTag(Follower follower, LimelightAprilTagSubsystem limelight) {
        follower.startTeleopDrive();
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < ALIGN_TIMEOUT_SECONDS) {
            follower.update();
            limelight.updateRobotYaw(Math.toDegrees(follower.getHeading()));
            limelight.update();

            if (!limelight.canSeeTag(TARGET_TAG_ID)) {
                follower.setTeleOpDrive(0, 0, 0, true);
                telemetry.addLine("Searching for tag " + TARGET_TAG_ID + "...");
                telemetry.update();
                continue;
            }

            double tx = limelight.getTx();
            if (Math.abs(tx) <= AIM_TOLERANCE_DEGREES) {
                follower.setTeleOpDrive(0, 0, 0, true);
                telemetry.addLine("Aligned on tag " + TARGET_TAG_ID);
                telemetry.update();
                break;
            }

            // Flip the sign here if the robot turns away from the tag on your robot.
            double turn = -AIM_KP * tx;
            follower.setTeleOpDrive(0, 0, turn, true);

            telemetry.addData("tx", tx);
            telemetry.update();
        }

        follower.setTeleOpDrive(0, 0, 0, true);
        follower.update();
    }
}
