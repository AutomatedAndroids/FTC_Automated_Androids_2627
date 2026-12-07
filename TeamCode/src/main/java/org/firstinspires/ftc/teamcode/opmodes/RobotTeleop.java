package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.Encoder;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.FieldNavigator;
import org.firstinspires.ftc.teamcode.pedro.GoalAligner;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.vision.AprilTagLocalizer;
import org.firstinspires.ftc.teamcode.vision.LimelightAprilTagSubsystem;

import java.util.ArrayList;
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
 * Vision: whenever the Limelight sees a goal AprilTag, AprilTagLocalizer corrects the field X/Y
 * (mount offsets in vision/VisionConstants).
 *
 * Goal aim (fixed turret): hold driver RIGHT BUMPER and GoalAligner overrides the turn stick to
 * point the shooter at this alliance's basket from the field pose; translation sticks still work.
 * Cancels auto-drive. Rumbles once when aligned.
 *
 * Auto-drive: driver D-pad left drives to the shoot spot, D-pad right to the far side, routing
 * around field obstacles with FieldNavigator (2 in clearance). Any stick input cancels it. Field
 * pose comes from the last autonomous (PoseStorage), so run an auto first or the start pose is a
 * guess. Shared by BlueTeleop and RedTeleop; red targets are blue's mirrored across x = 70.75.
 */
public abstract class RobotTeleop extends LinearOpMode {

    /** True for the red alliance TeleOp. */
    protected abstract boolean isRed();

    // Blue targets (x, y, heading deg). Red mirrors these across MIRROR_X.
    public static final double[] BLUE_SHOOT = {81.8, 9.8, 90};
    public static final double[] BLUE_FAR_SIDE = {81.8, 131.8, 270};
    // Blue auto start pose, used when TeleOp runs without an auto first.
    public static final double[] BLUE_DEFAULT_START = {132.75, 10.75, 180};
    public static final double MIRROR_X = 70.75;
    // Give up turning in place on the way and continue if the heading hasn't settled by then.
    public static final double TURN_TIMEOUT_S = 2.0;
    public static final double TURN_TOLERANCE_DEG = 3.0;

    private enum AutoDrive { OFF, FIRST_LEGS, TURN, FINAL_LEG }
    private AutoDrive autoDrive = AutoDrive.OFF;
    private Pose turnPose;
    private Path finalLeg;
    private final ElapsedTime turnTimer = new ElapsedTime();
    private String autoDriveStatus = "off";

    // Neither the FTC SDK nor FTCLib applies a joystick deadzone, so a stick that rests
    // slightly off center drives the robot on its own. Raise this if it still creeps.
    public static final double STICK_DEADZONE = 0.05;

    // "shooterball" servo twitch on gamepad1 A: swings to KICK, holds for TWITCH_MS, then returns
    // to REST. Tune these positions (0..1) to the servo's actual travel.
    public double SHOOTER_BALL_BIG = 0.54;
    public double SHOOTER_BALL_SMALL = 0.46;
    // Shooter target speed in motor RPM, adjusted live with the bumpers (RB up, LB down).
    public double shooterTargetRpm = 2600;
    public static final double SHOOTER_RPM_STEP = 50;
    // goBILDA 5202 motor encoder: 28 ticks per motor revolution.
    public static final double SHOOTER_TICKS_PER_REV = 28;
    public static final double SHOOTER_BALL_TWITCH_MS = 150;
    // Shoot cycle (driver Y): shooter runs the whole time while the feeder pulses on/off.
    public static final double FEED_ON_S = 2.0;
    public static final double FEED_OFF_S = 0.3;
    // The feeder waits until the shooter RPM has stayed within SHOOTER_READY_RPM of the target for
    // SHOOTER_STABLE_S in a row, so the overshoot from the untuned velocity PID doesn't count.
    // SHOOTER_SPINUP_TIMEOUT_S starts feeding anyway if it never settles.
    public static final double SHOOTER_READY_RPM = 100;
    public static final double SHOOTER_STABLE_S = 0.3;
    public static final double SHOOTER_SPINUP_TIMEOUT_S = 3.0;

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        boolean poseFromAuto = PoseStorage.pose != null;
        follower.setPose(poseFromAuto ? PoseStorage.pose : alliancePose(BLUE_DEFAULT_START));

        LimelightAprilTagSubsystem limelight = new LimelightAprilTagSubsystem(hardwareMap);
        AprilTagLocalizer tagLocalizer = new AprilTagLocalizer(limelight);
        GoalAligner goalAligner = new GoalAligner(isRed());
        boolean wasAligned = false;

        GamepadEx driverOp = new GamepadEx(gamepad1);
        GamepadEx operaterOp = new GamepadEx(gamepad2);

        Servo shooterBall = hardwareMap.get(Servo.class, "shooterball");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor feed = hardwareMap.get(DcMotor.class, "feed");
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shoot");

//        DcMotorEx shooter_encoder = hardwareMap.get(DcMotorEx.class, "shooter_encoder");

        ShooterConstants.apply(shooter);
        intake.setDirection(DcMotor.Direction.REVERSE);
        shooterBall.setPosition(SHOOTER_BALL_BIG);
        ElapsedTime twitchTimer = new ElapsedTime();
        boolean big = true;
        boolean intaking = false;
        boolean shooting = false;
        boolean shooterReady = false;
        ElapsedTime shootTimer = new ElapsedTime();
        ElapsedTime spinupTimer = new ElapsedTime();
        ElapsedTime stableTimer = new ElapsedTime();

        waitForStart();

        while (opModeIsActive()) {
            driverOp.readButtons();
            operaterOp.readButtons();
            follower.update();
            limelight.updateRobotYaw(Math.toDegrees(follower.pose().heading()));
            limelight.update();
            tagLocalizer.update(follower);

            // GamepadEx.getLeftY() already un-inverts the SDK's stick axis, so don't negate again.
            double forward = deadzone(driverOp.getLeftY());
            double strafe = deadzone(-driverOp.getLeftX());
            double turn = deadzone(-driverOp.getRightX());

            double ticksPerSecond = shooter.getVelocity();
            double rpm = (ticksPerSecond / SHOOTER_TICKS_PER_REV) * 60.0;

            boolean aiming = driverOp.getButton(GamepadKeys.Button.RIGHT_BUMPER);
            if (aiming && autoDrive != AutoDrive.OFF) {
                autoDrive = AutoDrive.OFF;
                autoDriveStatus = "cancelled by aim";
            }
            boolean aligned = goalAligner.isAligned(follower.pose());
            if (aiming && aligned && !wasAligned) gamepad1.rumble(150);
            wasAligned = aiming && aligned;

            if (aiming) {
                // D-pad auto-drive is ignored while aiming.
            } else if (autoDrive == AutoDrive.OFF) {
                if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
                    startAutoDrive(follower, alliancePose(BLUE_SHOOT), "shoot spot");
                } else if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
                    startAutoDrive(follower, alliancePose(BLUE_FAR_SIDE), "far side");
                }
            } else if (forward != 0 || strafe != 0 || turn != 0) {
                autoDrive = AutoDrive.OFF;
                autoDriveStatus = "cancelled by stick";
            }

            if (aiming) {
                // Driver translates; the aligner owns the turn.
                follower.manual(forward, strafe,
                        goalAligner.turnPower(follower.pose(), follower.velocity().omega));
            } else if (autoDrive == AutoDrive.OFF) {
                // Robot-centric. For field-centric, wrap with ManualDrive.fieldCentric(..., follower.pose().heading()).
                follower.manual(forward, strafe, turn);
            } else {
                updateAutoDrive(follower);
            }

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
            // Operator holds X to spit balls back out; releasing restores the driver's B toggle state.
            if (operaterOp.getButton(GamepadKeys.Button.X)) {
                intake.setPower(-1);
            } else if (operaterOp.wasJustReleased(GamepadKeys.Button.X)) {
                intake.setPower(intaking ? 1 : 0);
            }
            // Shoot cycle: Y starts it (Y again stops it). Shooter runs the whole time; the feeder
            // runs FEED_ON_S, pauses FEED_OFF_S, and repeats. Moving the drive sticks ends it.
            boolean driving = forward != 0 || strafe != 0 || turn != 0;
            if (driverOp.wasJustPressed(GamepadKeys.Button.Y)) {
                shooting = !shooting;
                if (shooting) {
                    shooter.setVelocity(rpmToTicksPerSecond(shooterTargetRpm));
                    shooterReady = false;
                    spinupTimer.reset();
                    stableTimer.reset();
                }
            } else if (shooting && driving) {
                shooting = false;
            }
            if (shooting && !shooterReady) {
                feed.setPower(0);
                if (Math.abs(rpm - shooterTargetRpm) > SHOOTER_READY_RPM) stableTimer.reset();
                if (stableTimer.seconds() >= SHOOTER_STABLE_S
                        || spinupTimer.seconds() >= SHOOTER_SPINUP_TIMEOUT_S) {
                    shooterReady = true;
                    shootTimer.reset();
                }
            }
            if (shooting && shooterReady) {
                boolean feedOn = shootTimer.seconds() % (FEED_ON_S + FEED_OFF_S) < FEED_ON_S;
                feed.setPower(feedOn ? 1 : 0);
            } else if (!shooting) {
                shooter.setPower(0);
                feed.setPower(0);
            }
            if (operaterOp.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
                shooterTargetRpm += SHOOTER_RPM_STEP;
                if (shooting) shooter.setVelocity(rpmToTicksPerSecond(shooterTargetRpm));
            }
            if (operaterOp.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) {
                shooterTargetRpm = Math.max(0, shooterTargetRpm - SHOOTER_RPM_STEP);
                if (shooting) shooter.setVelocity(rpmToTicksPerSecond(shooterTargetRpm));
            }
            if (operaterOp.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
                SHOOTER_BALL_SMALL = SHOOTER_BALL_SMALL-.01;
            }
            if (operaterOp.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
                SHOOTER_BALL_SMALL = SHOOTER_BALL_SMALL+.01;
            }
            if (operaterOp.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
                SHOOTER_BALL_BIG = SHOOTER_BALL_BIG-.01;
            }
            if (operaterOp.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
                SHOOTER_BALL_BIG = SHOOTER_BALL_BIG+.01;
            }

            telemetry.addData("alliance", isRed() ? "RED" : "BLUE");
            telemetry.addData("pose source", poseFromAuto ? "auto" : "DEFAULT START (run an auto first)");
            telemetry.addData("auto-drive (dpad L/R)", autoDriveStatus);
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
            telemetry.addData("goal aim (hold RB)", aiming ? (aligned ? "ALIGNED" : "aiming") : "off");
            telemetry.addData("goal dist (in) / heading err (deg)", "%.1f / %.1f",
                    goalAligner.distanceToGoal(follower.pose()),
                    Math.toDegrees(goalAligner.headingError(follower.pose())));
            telemetry.addData("tag relocalize", tagLocalizer.getStatus());
            telemetry.addData("tag corrections", tagLocalizer.getCorrectionCount());
            telemetry.addData("shooter ball big", SHOOTER_BALL_BIG);
            telemetry.addData("shooter ball big deg", SHOOTER_BALL_BIG * 57.2958);
            telemetry.addData("shooter ball small", SHOOTER_BALL_SMALL);
            telemetry.addData("shooter ball small deg", SHOOTER_BALL_SMALL * 57.2958);
            telemetry.addData("shoot cycle (Y, sticks stop)",
                    !shooting ? "off" : shooterReady ? "FEEDING" : "spinning up");
            telemetry.addData("intake reversing (gp2 X)", operaterOp.getButton(GamepadKeys.Button.X));
            telemetry.addData("shooter target rpm (gp2 RB/LB)", "%.0f", shooterTargetRpm);
            telemetry.addData("shooter speed", "%.0f", rpm);
            telemetry.update();
        }
    }

    /** Converts a blue {x, y, headingDeg} into this alliance's Pose. */
    private Pose alliancePose(double[] blue) {
        double x = blue[0], headingDeg = blue[2];
        if (isRed()) {
            x = 2 * MIRROR_X - x;
            headingDeg = 180 - headingDeg;
        }
        return new Pose(x, blue[1], Math.toRadians(headingDeg));
    }

    /**
     * Plans an obstacle-avoiding route to target and starts following it. Route: hold the current
     * heading to the first waypoint, turn along the open-field legs (or in place at the last
     * waypoint), then drive the final leg at the target heading.
     */
    private void startAutoDrive(Follower follower, Pose target, String name) {
        Pose start = follower.pose();
        List<double[]> route = FieldNavigator.plan(start.x(), start.y(), start.heading(),
                target.x(), target.y(), target.heading());
        if (route == null) {
            autoDriveStatus = "NO SAFE ROUTE to " + name;
            gamepad1.rumble(300);
            return;
        }
        autoDriveStatus = "driving to " + name;

        if (route.size() == 2) {
            follower.follow(line(start, target).linear(start, target));
            autoDrive = AutoDrive.FINAL_LEG;
            return;
        }

        // Waypoints N1..Nk; heading turns from start to target spread over N1 -> Nk by distance.
        int k = route.size() - 2;
        double[] cumulative = new double[k];
        for (int i = 1; i < k; i++) {
            double[] a = route.get(i), b = route.get(i + 1);
            cumulative[i] = cumulative[i - 1] + Math.hypot(b[0] - a[0], b[1] - a[1]);
        }
        double turnTotal = FieldNavigator.angleDiff(start.heading(), target.heading());
        Pose[] waypoints = new Pose[k];
        for (int i = 0; i < k; i++) {
            double fraction = k == 1 ? 0 : cumulative[i] / cumulative[k - 1];
            double[] p = route.get(i + 1);
            waypoints[i] = new Pose(p[0], p[1], start.heading() + fraction * turnTotal);
        }

        List<Path> legs = new ArrayList<>();
        legs.add(line(start, waypoints[0]).constant(start));
        for (int i = 0; i < k - 1; i++) {
            legs.add(line(waypoints[i], waypoints[i + 1]).linear(waypoints[i], waypoints[i + 1]));
        }
        Pose last = waypoints[k - 1];
        turnPose = new Pose(last.x(), last.y(), target.heading());
        finalLeg = line(turnPose, target).constant(target);

        follower.follow(legs.size() == 1 ? legs.get(0) : Paths.path(legs.toArray(new Path[0])));
        autoDrive = AutoDrive.FIRST_LEGS;
    }

    private void updateAutoDrive(Follower follower) {
        switch (autoDrive) {
            case FIRST_LEGS:
                if (!follower.isBusy()) {
                    follower.hold(turnPose);
                    turnTimer.reset();
                    autoDrive = AutoDrive.TURN;
                }
                break;
            case TURN:
                double error = FieldNavigator.angleDiff(follower.pose().heading(), turnPose.heading());
                if (Math.abs(Math.toDegrees(error)) < TURN_TOLERANCE_DEG || turnTimer.seconds() > TURN_TIMEOUT_S) {
                    follower.follow(finalLeg);
                    autoDrive = AutoDrive.FINAL_LEG;
                }
                break;
            case FINAL_LEG:
                if (!follower.isBusy()) {
                    autoDrive = AutoDrive.OFF;
                    autoDriveStatus = "arrived";
                }
                break;
            default:
                break;
        }
    }

    private static double rpmToTicksPerSecond(double rpm) {
        return rpm / 60.0 * SHOOTER_TICKS_PER_REV;
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }
}
