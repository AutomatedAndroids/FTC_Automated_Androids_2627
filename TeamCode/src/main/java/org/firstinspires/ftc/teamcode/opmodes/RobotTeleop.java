package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.controller.PController;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.LimelightAprilTagSubsystem;

import java.util.List;

/**
 * Driver-controlled TeleOp.
 *
 * Drivetrain + localization: the Pedro Pathing Follower drives the mecanum base directly
 * (via Constants.drivetrainConfig) and tracks field pose off the goBILDA Pinpoint the whole match,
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

    // Neither the FTC SDK nor FTCLib applies a joystick deadzone, so a stick that rests
    // slightly off center drives the robot on its own. Raise this if it still creeps.
    public static final double STICK_DEADZONE = 0.05;

    // "shooterball" servo twitch on gamepad1 A: swings to KICK, holds for TWITCH_MS, then returns
    // to REST. Tune these positions (0..1) to the servo's actual travel.
    public double SHOOTER_BALL_BIG = 0.54;
    public double SHOOTER_BALL_SMALL = 0.46;
    public static final double TARGET_VELOCITY = (2000/60)*28;
    public static final double SHOOTER_BALL_TWITCH_MS = 150;

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        LimelightAprilTagSubsystem limelight = new LimelightAprilTagSubsystem(hardwareMap);
        PController aimController = new PController(AIM_KP);

        GamepadEx driverOp = new GamepadEx(gamepad1);

        Servo shooterBall = hardwareMap.get(Servo.class, "shooterball");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor feed = hardwareMap.get(DcMotor.class, "feed");
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shoot");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setDirection(DcMotor.Direction.REVERSE);
        shooterBall.setPosition(SHOOTER_BALL_BIG);
        ElapsedTime twitchTimer = new ElapsedTime();
        boolean big = true;
        boolean intaking = false;
        boolean feeding = false;
        boolean shooting = false;

        waitForStart();

        while (opModeIsActive()) {
            driverOp.readButtons();
            follower.update();
            limelight.updateRobotYaw(Math.toDegrees(follower.pose().heading()));
            limelight.update();

            // GamepadEx.getLeftY() already un-inverts the SDK's stick axis, so don't negate again.
            double forward = deadzone(driverOp.getLeftY());
            double strafe = deadzone(-driverOp.getLeftX());
            double turn = deadzone(-driverOp.getRightX());

//            boolean aimAssist = driverOp.getButton(GamepadKeys.Button.RIGHT_BUMPER);
//            if (aimAssist && limelight.canSeeTag(TARGET_TAG_ID)) {
//                turn = -aimController.calculate(limelight.getTx(), 0);
//            }

            // Robot-centric. For field-centric, wrap with ManualDrive.fieldCentric(..., follower.pose().heading()).
            follower.manual(forward, strafe, turn);

            // Non-blocking so driving keeps working while the servo twitches.
            if (driverOp.wasJustPressed(GamepadKeys.Button.A)) {
                if(big){
                    shooterBall.setPosition(SHOOTER_BALL_BIG);
                    big = false;
                }else{
                    shooterBall.setPosition(SHOOTER_BALL_SMALL);
                    big = true;

                }
            }
            if(driverOp.wasJustPressed(GamepadKeys.Button.X)){
                if(intaking){
                    intake.setPower(0);
                    intaking = false;
                }else{
                    intake.setPower(1);
                    intaking = true;
                }
            }
            if(driverOp.wasJustPressed(GamepadKeys.Button.Y)){
                if(feeding) {
                    feed.setPower(0);
                    feeding = false;
                }else{
                    feed.setPower(1);
                    feeding = true;
                }
            }
            if(driverOp.wasJustPressed(GamepadKeys.Button.B)){
                if(shooting){
                    shooter.setPower(0);
                    shooting = false;
                }
                else{
                    shooter.setVelocity(TARGET_VELOCITY);
                    shooting = true;
                }
            }
            if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
                SHOOTER_BALL_SMALL = SHOOTER_BALL_SMALL-.01;
            }
            if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
                SHOOTER_BALL_SMALL = SHOOTER_BALL_SMALL+.01;
            }
            if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
                SHOOTER_BALL_BIG = SHOOTER_BALL_BIG-.01;
            }
            if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
                SHOOTER_BALL_BIG = SHOOTER_BALL_BIG+.01;
            }

            telemetry.addData("raw sticks (ly/lx/rx)", "%.3f / %.3f / %.3f",
                    gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading (deg)", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("limelight target", limelight.hasTarget());
            telemetry.addData("limelight tx", limelight.getTx());
            List<Integer> tagIds = limelight.getVisibleTagIds();
            telemetry.addData("april tag id(s)", tagIds.isEmpty() ? "none" : tagIds.toString());
            for (LLResultTypes.FiducialResult tag : limelight.getFiducials()) {
                telemetry.addData("tag " + tag.getFiducialId() + " angle to ground (deg)", "%.1f",
                        LimelightAprilTagSubsystem.getTagAngleToGroundDeg(tag));
            }
//            telemetry.addData("aim assist active", aimAssist);
            telemetry.addData("shooter ball big", SHOOTER_BALL_BIG);
            telemetry.addData("shooter ball big deg", SHOOTER_BALL_BIG * 57.2958);
            telemetry.addData("shooter ball small", SHOOTER_BALL_SMALL);
            telemetry.addData("shooter ball small deg", SHOOTER_BALL_SMALL * 57.2958);
            telemetry.update();
        }
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }
}
