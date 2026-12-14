package org.firstinspires.ftc.teamcode.vision;

import static org.firstinspires.ftc.teamcode.vision.VisionConstants.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * Corrects the Follower's field X/Y whenever the Limelight sees a goal AprilTag.
 *
 * How the position is computed (no Limelight web-UI camera pose needed; the mount comes from
 * VisionConstants):
 *  1. Distance camera -> tag: length of the tag's 3D position in camera space (from the
 *     Limelight's PnP solve; independent of axis conventions), flattened to the floor plane using
 *     the known tag and camera heights. Backup if no 3D pose: (tagZ - camZ) / tan(pitch + ty).
 *  2. Direction camera -> tag on the field: robot heading (Pinpoint IMU) + camera yaw - tx.
 *  3. Camera position = tag position - distance along that direction.
 *  4. Robot center = camera position - camera mount offset rotated by the robot heading.
 * Heading itself is NOT changed: the Pinpoint IMU heading is more accurate than a single tag.
 *
 * Bad frames are filtered (stale, spinning, too fast, too far), several consecutive frames must
 * agree before anything is applied, and the correction is blended in (see VisionConstants).
 *
 * Call update(...) once per loop AFTER follower.update() and limelight.update().
 */
public class AprilTagLocalizer {

    private final LimelightAprilTagSubsystem limelight;

    private double lastResultTimestamp = Double.NaN;
    private Pose previousEstimate = null;
    private int agreeingFrames = 0;

    // For telemetry.
    private Pose lastEstimate = null;
    private int lastTagId = -1;
    private double lastDistanceIn = Double.NaN;
    private String status = "no tag yet";
    private int corrections = 0;

    public AprilTagLocalizer(LimelightAprilTagSubsystem limelight) {
        this.limelight = limelight;
    }

    /**
     * Runs the vision update and, if a trustworthy estimate is available, moves the Follower's
     * pose toward it. Returns true if the pose was corrected this loop.
     */
    public boolean update(Follower follower) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            status = "no tag";
            return false;
        }
        // The Limelight runs slower than our loop: only process each frame once.
        if (result.getTimestamp() == lastResultTimestamp) return false;
        lastResultTimestamp = result.getTimestamp();

        if (result.getStaleness() > MAX_STALENESS_MS) return reject("stale frame");
        Velocity v = follower.velocity();
        if (Math.abs(Math.toDegrees(v.omega)) > MAX_TURN_RATE_DEG_S) return reject("turning too fast");
        if (v.linSpeed() > MAX_SPEED_IN_S) return reject("driving too fast");

        Pose odom = follower.pose();
        Pose estimate = estimateFromBestTag(result, odom.heading());
        if (estimate == null) return false; // status set inside

        lastEstimate = estimate;
        if (previousEstimate != null
                && Math.hypot(estimate.x() - previousEstimate.x(), estimate.y() - previousEstimate.y()) <= AGREE_IN) {
            agreeingFrames++;
        } else {
            agreeingFrames = 1;
        }
        previousEstimate = estimate;
        if (agreeingFrames < MIN_AGREEING_FRAMES) {
            status = "waiting for agreeing frames (" + agreeingFrames + "/" + MIN_AGREEING_FRAMES + ")";
            return false;
        }

        double dx = estimate.x() - odom.x(), dy = estimate.y() - odom.y();
        double gain = Math.hypot(dx, dy) > SNAP_IN ? 1.0 : CORRECTION_GAIN;
        follower.setPose(new Pose(odom.x() + gain * dx, odom.y() + gain * dy, odom.heading()));
        corrections++;
        status = String.format("correcting off tag %d (%.0f in away)", lastTagId, lastDistanceIn);
        return true;
    }

    /** Robot pose estimate from the closest usable goal tag, or null. Heading is passed through. */
    private Pose estimateFromBestTag(LLResult result, double headingRad) {
        Pose best = null;
        double bestDist = Double.POSITIVE_INFINITY;
        int bestId = -1;
        String why = "no goal tag visible";
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            double[] tag = tagPedro(f.getFiducialId());
            if (tag == null) continue;
            double dist = horizontalDistance(f, tag[2]);
            if (Double.isNaN(dist)) {
                why = "bad distance on tag " + f.getFiducialId();
                continue;
            }
            if (dist > MAX_TAG_DISTANCE_IN) {
                why = String.format("tag %d too far (%.0f in)", f.getFiducialId(), dist);
                continue;
            }
            if (dist < bestDist) {
                bestDist = dist;
                bestId = f.getFiducialId();
                best = robotPoseFromTag(tag[0], tag[1], dist, f.getTargetXDegreesNoCrosshair(), headingRad);
            }
        }
        if (best == null) {
            status = why;
            agreeingFrames = 0;
            return null;
        }
        lastTagId = bestId;
        lastDistanceIn = bestDist;
        return best;
    }

    /** Floor-plane distance from the camera lens to the tag center, inches. NaN if unusable. */
    static double horizontalDistance(LLResultTypes.FiducialResult f, double tagZ) {
        double dz = tagZ - CAMERA_Z_IN;
        Pose3D tagInCamera = f.getTargetPoseCameraSpace();
        if (tagInCamera != null) {
            Position p = tagInCamera.getPosition().toUnit(DistanceUnit.INCH);
            double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            // The SDK reports an all-zero pose when the Limelight didn't solve one.
            if (range > 1.0) {
                return range > Math.abs(dz) ? Math.sqrt(range * range - dz * dz) : Double.NaN;
            }
        }
        // Backup: classic Limelight angle-based distance.
        double angle = Math.toRadians(CAMERA_PITCH_DEG + f.getTargetYDegreesNoCrosshair());
        if (Math.abs(Math.tan(angle)) < 1e-3) return Double.NaN;
        double d = dz / Math.tan(angle);
        return d > 0 ? d : Double.NaN;
    }

    /**
     * Pure geometry (unit-testable): robot center pose given the tag's Pedro position, the
     * floor-plane camera->tag distance, tx (deg, positive = tag right of image center) and the
     * robot heading (rad, Pedro convention: CCW positive).
     */
    public static Pose robotPoseFromTag(double tagX, double tagY, double distIn,
                                        double txDeg, double headingRad) {
        double bearing = headingRad + Math.toRadians(CAMERA_YAW_DEG) - Math.toRadians(txDeg);
        double camX = tagX - distIn * Math.cos(bearing);
        double camY = tagY - distIn * Math.sin(bearing);
        double c = Math.cos(headingRad), s = Math.sin(headingRad);
        double robotX = camX - (c * CAMERA_X_IN - s * CAMERA_Y_IN);
        double robotY = camY - (s * CAMERA_X_IN + c * CAMERA_Y_IN);
        return new Pose(robotX, robotY, headingRad);
    }

    private boolean reject(String why) {
        status = why;
        agreeingFrames = 0;
        return false;
    }

    /** Last raw vision estimate (before blending), or null. */
    public Pose getLastEstimate() {
        return lastEstimate;
    }

    public String getStatus() {
        return status;
    }

    public int getCorrectionCount() {
        return corrections;
    }
}
