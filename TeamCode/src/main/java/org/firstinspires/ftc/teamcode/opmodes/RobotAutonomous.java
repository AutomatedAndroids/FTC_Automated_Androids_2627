package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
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
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        LimelightAprilTagSubsystem limelight = new LimelightAprilTagSubsystem(hardwareMap);

        Path drivePath = line(startPose, endPose).linear(startPose, endPose);

        waitForStart();
        if (isStopRequested()) return;

        follower.follow(drivePath);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();

            // Relocalize off the AprilTag whenever one is visible, fusing it with the Pinpoint
            // pose Pedro is already tracking. See LimelightAprilTagSubsystem.getFieldPoseMT2().
            limelight.updateRobotYaw(Math.toDegrees(follower.pose().heading()));
            limelight.update();
            Pose visionPose = limelight.getFieldPoseMT2();
            if (visionPose != null) {
                follower.setPose(visionPose);
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.update();
        }

        alignToTag(follower, limelight);
    }

    /** Spins in place to center TARGET_TAG_ID using the Limelight, then stops. */
    private void alignToTag(Follower follower, LimelightAprilTagSubsystem limelight) {
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < ALIGN_TIMEOUT_SECONDS) {
            follower.update();
            limelight.updateRobotYaw(Math.toDegrees(follower.pose().heading()));
            limelight.update();

            if (!limelight.canSeeTag(TARGET_TAG_ID)) {
                follower.manual(0, 0, 0);
                telemetry.addLine("Searching for tag " + TARGET_TAG_ID + "...");
                telemetry.update();
                continue;
            }

            double tx = limelight.getTx();
            if (Math.abs(tx) <= AIM_TOLERANCE_DEGREES) {
                follower.manual(0, 0, 0);
                telemetry.addLine("Aligned on tag " + TARGET_TAG_ID);
                telemetry.update();
                break;
            }

            // Flip the sign here if the robot turns away from the tag on your robot.
            double turn = -AIM_KP * tx;
            follower.manual(0, 0, turn);

            telemetry.addData("tx", tx);
            telemetry.update();
        }

        follower.stop();
        follower.update();
    }
}
