package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.vision.VisionConstants;

/**
 * Aims the robot's fixed shooter at the alliance basket (goal) using the field pose. Because the
 * pose is kept accurate by AprilTagLocalizer, this works even when the tag is out of view.
 *
 * TeleOp: use turnPower(...) as the turn input so the driver can still translate while aiming.
 * Auto: follower.hold(aimPose(follower.pose())) turns in place with Pedro's own heading control.
 *
 * Pedro coordinates (inches), headings radians, CCW positive.
 */
public class GoalAligner {

    /**
     * Blue basket aim point (Pedro inches). Defaults to the blue goal AprilTag's field position;
     * nudge toward the corner (smaller x, larger y) if shots consistently land on the tag side of
     * the opening. Red is mirrored across VisionConstants.FIELD_CENTER_IN.
     */
    public static double BLUE_GOAL_X =
            VisionConstants.tagPedro(VisionConstants.BLUE_GOAL_TAG_ID)[0];
    public static double BLUE_GOAL_Y =
            VisionConstants.tagPedro(VisionConstants.BLUE_GOAL_TAG_ID)[1];

    /**
     * Direction the fixed shooter fires relative to the robot front: 0 = out the front,
     * 180 = out the back, positive = toward the robot's left.
     */
    public static double SHOOTER_HEADING_OFFSET_DEG = 0.0;

    // Turn controller (TeleOp). Power per radian of error, and damping per rad/s of turn rate.
    // If the robot turns AWAY from the goal, something upstream is mirrored: check
    // SHOOTER_HEADING_OFFSET_DEG and the Pinpoint heading direction before flipping signs here.
    public static double KP = 1.6;
    public static double KD = 0.12;
    /** Minimum power to overcome static friction once outside the tolerance. */
    public static double MIN_TURN_POWER = 0.06;
    public static double MAX_TURN_POWER = 0.8;
    public static double TOLERANCE_DEG = 1.5;

    private final boolean red;

    public GoalAligner(boolean red) {
        this.red = red;
    }

    /** Aim point for this alliance. */
    public double goalX() {
        return red ? 2 * VisionConstants.FIELD_CENTER_IN - BLUE_GOAL_X : BLUE_GOAL_X;
    }

    public double goalY() {
        return BLUE_GOAL_Y;
    }

    /** Robot heading (rad) that points the shooter at the goal from the robot's current spot. */
    public double targetHeading(Pose robot) {
        double toGoal = Math.atan2(goalY() - robot.y(), goalX() - robot.x());
        return toGoal - Math.toRadians(SHOOTER_HEADING_OFFSET_DEG);
    }

    /** Signed error target - current, in (-pi, pi]. Positive = need to turn left (CCW). */
    public double headingError(Pose robot) {
        return FieldNavigator.angleDiff(robot.heading(), targetHeading(robot));
    }

    public double distanceToGoal(Pose robot) {
        return Math.hypot(goalX() - robot.x(), goalY() - robot.y());
    }

    public boolean isAligned(Pose robot) {
        return Math.abs(Math.toDegrees(headingError(robot))) <= TOLERANCE_DEG;
    }

    /** Current position with the aimed heading, for follower.hold(...). */
    public Pose aimPose(Pose robot) {
        return new Pose(robot.x(), robot.y(), targetHeading(robot));
    }

    /**
     * Turn input for follower.manual(forward, strafe, turn) (positive = CCW).
     * omegaRadPerS = follower.velocity().omega, used for damping.
     */
    public double turnPower(Pose robot, double omegaRadPerS) {
        double error = headingError(robot);
        if (Math.abs(Math.toDegrees(error)) <= TOLERANCE_DEG) return 0;
        double power = KP * error - KD * omegaRadPerS;
        if (Math.abs(power) < MIN_TURN_POWER) power = Math.copySign(MIN_TURN_POWER, error);
        return Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, power));
    }
}
