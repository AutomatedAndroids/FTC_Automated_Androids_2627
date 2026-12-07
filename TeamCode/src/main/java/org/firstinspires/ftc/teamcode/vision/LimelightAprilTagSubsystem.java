package org.firstinspires.ftc.teamcode.vision;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.ArrayList;
import java.util.List;

/**
 * Wraps a Limelight 3A running an AprilTag pipeline.
 *
 * "limelight" must match the USB webcam name configured on the Driver Station.
 * Set the pipeline index for your AprilTag pipeline (configured in the Limelight web UI at
 * http://limelight.local:5801) via DEFAULT_PIPELINE below.
 *
 * For MegaTag2 field-space localization (getBotpose_MT2) you must call updateRobotYaw(...)
 * with your current robot heading (from the Pedro Follower / Pinpoint) every loop BEFORE
 * reading a result, since MT2 needs an external heading estimate to disambiguate pose.
 */
public class LimelightAprilTagSubsystem extends SubsystemBase {

    public static final int DEFAULT_PIPELINE = 0;

    private final Limelight3A limelight;
    private LLResult latestResult;

    public LimelightAprilTagSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, "limelight");
    }

    public LimelightAprilTagSubsystem(HardwareMap hardwareMap, String hardwareMapName) {
        limelight = hardwareMap.get(Limelight3A.class, hardwareMapName);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(DEFAULT_PIPELINE);
        limelight.start();
    }

    /** Call once per loop before reading results, so MegaTag2 can fuse in the robot's heading. */
    public void updateRobotYaw(double yawDegrees) {
        limelight.updateRobotOrientation(yawDegrees);
    }

    /** Call once per loop to refresh the cached result used by the getters below. */
    public void update() {
        latestResult = limelight.getLatestResult();
    }

    /** Result cached by the last update(), or null. */
    public LLResult getLatestResult() {
        return latestResult;
    }

    public boolean hasTarget() {
        return latestResult != null && latestResult.isValid();
    }

    /** Horizontal offset from crosshair to target, in degrees. Positive = target is to the right. */
    public double getTx() {
        return hasTarget() ? latestResult.getTx() : 0.0;
    }

    /** Vertical offset from crosshair to target, in degrees. */
    public double getTy() {
        return hasTarget() ? latestResult.getTy() : 0.0;
    }

    /** Target area, 0-100 as a percentage of the image. */
    public double getTa() {
        return hasTarget() ? latestResult.getTa() : 0.0;
    }

    public List<LLResultTypes.FiducialResult> getFiducials() {
        return hasTarget() ? latestResult.getFiducialResults() : List.of();
    }

    /** IDs of every AprilTag currently visible (empty if none). */
    public List<Integer> getVisibleTagIds() {
        List<Integer> ids = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : getFiducials()) {
            ids.add(f.getFiducialId());
        }
        return ids;
    }

    public LLResultTypes.FiducialResult getTag(int id) {
        for (LLResultTypes.FiducialResult f : getFiducials()) {
            if (f.getFiducialId() == id) { return f; }
        }
        return null;
    }

    /**
     * Angle in degrees between the plane of the tag and the ground plane: 90 = tag mounted
     * vertically, 0 = tag lying flat. Returns NaN if the tag's 3D pose isn't available.
     *
     * Uses the tag pose in robot space, where a tag squarely facing the robot has zero rotation
     * and its face normal points along robot +X. Yaw and roll spin the tag about axes that keep
     * its tilt unchanged, so only pitch tips it toward the floor: angle = 90 - |pitch|.
     * Assumes the robot is sitting flat and the camera's mounting pose is set correctly in the
     * Limelight web UI. Otherwise robot space doesn't line up with the field.
     */
    public static double getTagAngleToGroundDeg(LLResultTypes.FiducialResult tag) {
        Pose3D tagPose = tag.getTargetPoseRobotSpace();
        if (tagPose == null) return Double.NaN;
        return 90.0 - Math.abs(tagPose.getOrientation().getPitch());
    }

    public static double getTagAngleYaw(LLResultTypes.FiducialResult tag) {
        Pose3D tagPose = tag.getTargetPoseRobotSpace();
        if (tagPose == null) return Double.NaN;
        return tagPose.getOrientation().getYaw();
    }

    /** True if the given AprilTag id is currently visible. */
    public boolean canSeeTag(int id) {
        for (LLResultTypes.FiducialResult f : getFiducials()) {
            if (f.getFiducialId() == id) return true;
        }
        return false;
    }

    /**
     * Field-space robot pose from MegaTag2, converted into Pedro Pathing's coordinate system so
     * it can be passed straight to follower.setPose(...) to relocalize off the AprilTag
     * (conversion from https://pedropathing.com/docs/pathing/reference/coordinates).
     * Requires updateRobotYaw(...) to have been called this loop, and a tag to be visible.
     * Returns null if no valid MegaTag2 pose is available.
     */
    public Pose getFieldPoseMT2() {
        if (!hasTarget()) return null;
        Pose3D botpose = latestResult.getBotpose_MT2();
        if (botpose == null) return null;
        // Limelight reports meters in FTC field coordinates (origin at field center); Pedro Pathing
        // works in inches with the origin in the bottom-left corner and axes rotated 90 degrees.
        // Pedro 3 has no built-in converter, so rotate + translate by hand. Field center is
        // VisionConstants.FIELD_CENTER_IN (70.75 on this team's 141.5 in field, not 72).
        // Prefer AprilTagLocalizer, which uses the camera mount from VisionConstants instead of
        // the camera pose configured in the Limelight web UI.
        double xIn = botpose.getPosition().x * 39.3700787;
        double yIn = botpose.getPosition().y * 39.3700787;
        double headingRad = Math.toRadians(botpose.getOrientation().getYaw());
        double[] xy = VisionConstants.ftcToPedro(xIn, yIn);
        return new Pose(xy[0], xy[1], headingRad - Math.PI / 2);
    }

    public Limelight3A getLimelight() {
        return limelight;
    }
}
