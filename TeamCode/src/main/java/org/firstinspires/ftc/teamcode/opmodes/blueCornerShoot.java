package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;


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
@Autonomous(name = "Blue Corner Shoot", group = "Competition")
public class blueCornerShoot extends LinearOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Shooting at the end of path1: intake, feed and shooter all run together for this long.
    public static final double SHOOT_SECONDS = 8.0;
    public static final double SHOOTER_RPM = 2300;
    // goBILDA 5202 motor encoder: 28 ticks per motor revolution.
    public static final double SHOOTER_TICKS_PER_REV = 28;

    private Follower follower;
    private DcMotor intake;
    private DcMotor feed;
    private DcMotorEx shooter;



    private final Pose start = poseFactory.of(132.75, 10.75, 180);
    private final Pose point1 = poseFactory.of(82.75, 25.75, 270);
    private final Pose point2 = poseFactory.of(82.75, 131.75, 270);
    private final Pose point3 = poseFactory.of(82.75, 18.75, 270);
    private final Pose point4 = poseFactory.of(128.00, 17.75, 270);

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }


    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // Same motor setup as RobotTeleop.
        intake = hardwareMap.get(DcMotor.class, "intake");
        feed = hardwareMap.get(DcMotor.class, "feed");
        shooter = hardwareMap.get(DcMotorEx.class, "shoot");
        ShooterConstants.apply(shooter);
        intake.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();
        if (isStopRequested()) return;
        shooter.setVelocity(SHOOTER_RPM / 60.0 * SHOOTER_TICKS_PER_REV);
        runPath(path1());
        runPath(path2());
        shoot();
        runPath(path3());
        runPath(path4());

        follower.stop();
        follower.update();
        PoseStorage.pose = follower.pose();
    }

    /** Runs intake, feed and shooter for SHOOT_SECONDS while holding position, then stops them. */
    private void shoot() {
        ElapsedTime timer = new ElapsedTime();
        intake.setPower(1);
        feed.setPower(1);
        timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 4) {
            follower.update();
            PoseStorage.pose = follower.pose();
            telemetry.addData("shooting", "%.1f / %.0f s", timer.seconds(), SHOOT_SECONDS);
            telemetry.addData("shooter rpm", "%.0f", shooter.getVelocity() / SHOOTER_TICKS_PER_REV * 60.0);
            telemetry.update();
        }

        shooter.setPower(0);
        intake.setPower(0);
        feed.setPower(0);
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


//import static com.pedropathing.api.Paths.*;
//import com.pedropathing.api.Paths;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//
//public class Paths {
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    private final Pose start = poseFactory.of(132.75, 10.75, 180);
//    private final Pose path1 = poseFactory.of(80.75, 8.75, 90);
//    private final Pose path1Control1 = poseFactory.of(79.75, 29.75, 0);
//    private final Pose point2Start = poseFactory.of(80.75, 8.75, 90);
//    private final Pose point2 = poseFactory.of(129.75, 19.75, 0);
//    private final Pose point2Control1 = poseFactory.of(85.75, 22.75, 0);
//
//    public Path path1() {
//        return Paths.curve(start, path1Control1, path1).linear(start, path1);
//    }
//
//    public Path path2() {
//        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
//    }
//}