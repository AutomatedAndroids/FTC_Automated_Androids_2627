package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.controller.PController;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.vision.LimelightAprilTagSubsystem;

/**
 * Driver-controlled TeleOp.
 *
 * Drivetrain + localization: the Pedro Pathing Follower drives the mecanum base directly
 * (via Constants.driveConstants) and tracks field pose off the goBILDA Pinpoint the whole match,
 * so autonomous-quality pose is available in TeleOp too (e.g. for endgame auto-align).
 *
 * Input handling: FTCLib's GamepadEx for clean button-edge detection.
 *
 * Vision: hold the right bumper to have a Limelight AprilTag lock override the turn stick and
 * spin the robot to face the target tag (FTCLib PController closes the loop on tx).
 */
@TeleOp(name = "Robot TeleOp", group = "Competition")
public class RobotTeleop extends LinearOpMode {

    // Set this to whichever tag id you want to auto-aim at.
    public static final int TARGET_TAG_ID = 20;

    // Tune this: output = kP * (tag tx in degrees). Flip the sign below if the robot turns
    // away from the tag instead of towards it.
    public static final double AIM_KP = 0.025;

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new com.pedropathing.geometry.Pose(0, 0, 0));
        follower.startTeleopDrive();

        LimelightAprilTagSubsystem limelight = new LimelightAprilTagSubsystem(hardwareMap);
        PController aimController = new PController(AIM_KP);

        GamepadEx driverOp = new GamepadEx(gamepad1);

        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            limelight.updateRobotYaw(Math.toDegrees(follower.getHeading()));
            limelight.update();

            double forward = -driverOp.getLeftY();
            double strafe = driverOp.getLeftX();
            double turn = -driverOp.getRightX();

            boolean aimAssist = driverOp.getButton(GamepadKeys.Button.RIGHT_BUMPER);
            if (aimAssist && limelight.canSeeTag(TARGET_TAG_ID)) {
                turn = -aimController.calculate(limelight.getTx(), 0);
            }

            follower.setTeleOpDrive(forward, strafe, turn, true);

            telemetry.addData("x", follower.getPose().getX());
            telemetry.addData("y", follower.getPose().getY());
            telemetry.addData("heading (deg)", Math.toDegrees(follower.getHeading()));
            telemetry.addData("limelight target", limelight.hasTarget());
            telemetry.addData("limelight tx", limelight.getTx());
            telemetry.addData("aim assist active", aimAssist);
            telemetry.update();
        }
    }
}
