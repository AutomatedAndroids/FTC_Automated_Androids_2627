package org.firstinspires.ftc.teamcode.vision;

/**
 * Everything the AprilTag relocalization needs to know about where the Limelight sits on the
 * robot and where the tags sit on the field. MEASURE AND FILL IN THE CAMERA MOUNT BLOCK.
 *
 * Robot frame used below (same as Pedro's robot frame):
 *   origin = robot center (the point Pedro/Pinpoint tracks; the pod offsets in
 *            pedro/Constants.localizerConfig are measured from this same point)
 *   +X     = toward the FRONT of the robot
 *   +Y     = toward the robot's LEFT side
 *   Z      = height above the FLOOR (not above the robot center)
 * All distances in inches, angles in degrees.
 */
public class VisionConstants {

    // ===================== LIMELIGHT MOUNT (measure on the robot) =====================

    /** Lens distance forward of robot center. Negative = behind center. */
    public static double CAMERA_X_IN = 0.0;
    /** Lens distance left of robot center. Negative = right of center. */
    public static double CAMERA_Y_IN = 0.0;
    /** Lens height above the floor. */
    public static double CAMERA_Z_IN = 10.0;
    /**
     * Direction the camera faces, relative to the robot front. 0 = straight ahead,
     * 180 = out the back, positive = turned toward the robot's left (counter-clockwise from above).
     */
    public static double CAMERA_YAW_DEG = 0.0;
    /**
     * Upward tilt of the camera, positive = looking up. Only used by the backup distance
     * estimate (when the Limelight doesn't report a 3D tag pose), but fill it in anyway.
     */
    public static double CAMERA_PITCH_DEG = 15.0;

    // ===================== FIELD / TAGS =====================

    /**
     * Pedro coordinate of the field center. The team's field model (FieldNavigator, RobotTeleop
     * MIRROR_X) puts the walls at 0 and 141.5, so the center is 70.75, not Pedro's nominal 72.
     */
    public static final double FIELD_CENTER_IN = 70.75;

    /**
     * Tags used for relocalization: {id, ftcX, ftcY, z} in inches, in the official FTC field frame
     * (origin at field center), copied from the SDK's AprilTagGameDatabase.getDecodeTagLibrary().
     * Only the two goal tags: the obelisk tags (21-23) aren't fixed to a known field pose.
     */
    public static final double[][] TAGS_FTC = {
            {20, -58.3727, -55.6425, 29.5}, // blue goal
            {24, -58.3727, 55.6425, 29.5},  // red goal
    };
    public static final int BLUE_GOAL_TAG_ID = 20;
    public static final int RED_GOAL_TAG_ID = 24;

    // ===================== RELOCALIZATION FILTERING =====================

    /** Ignore tags farther than this (horizontal distance). Range error grows with distance. */
    public static double MAX_TAG_DISTANCE_IN = 130.0;
    /** Ignore frames older than this. */
    public static double MAX_STALENESS_MS = 100.0;
    /** Ignore frames while spinning faster than this (camera latency smears the bearing). */
    public static double MAX_TURN_RATE_DEG_S = 90.0;
    /** Ignore frames while driving faster than this. */
    public static double MAX_SPEED_IN_S = 40.0;
    /** Consecutive frames that must agree (within AGREE_IN of each other) before correcting. */
    public static int MIN_AGREEING_FRAMES = 3;
    public static double AGREE_IN = 3.0;
    /**
     * Fraction of the vision-vs-odometry gap closed per accepted frame (0..1). Lower = smoother,
     * higher = trusts the camera more. Gaps bigger than SNAP_IN are closed in one step.
     */
    public static double CORRECTION_GAIN = 0.3;
    public static double SNAP_IN = 12.0;

    /** Converts FTC field coordinates (inches, origin at center) to Pedro {x, y}. */
    public static double[] ftcToPedro(double ftcX, double ftcY) {
        return new double[]{ftcY + FIELD_CENTER_IN, FIELD_CENTER_IN - ftcX};
    }

    /** Tag {pedroX, pedroY, z}, or null if the id isn't a relocalization tag. */
    public static double[] tagPedro(int id) {
        for (double[] t : TAGS_FTC) {
            if ((int) t[0] == id) {
                double[] xy = ftcToPedro(t[1], t[2]);
                return new double[]{xy[0], xy[1], t[3]};
            }
        }
        return null;
    }
}
