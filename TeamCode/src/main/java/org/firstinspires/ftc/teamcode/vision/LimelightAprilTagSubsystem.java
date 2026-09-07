package org.firstinspires.ftc.teamcode.vision;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.pedropathing.ftc.FTCCoordinates;
import com.pedropathing.geometry.PedroCoordinates;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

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
     * (mirrors the pattern from https://pedropathing.com/docs/pathing/examples/apriltags).
     * Requires updateRobotYaw(...) to have been called this loop, and a tag to be visible.
     * Returns null if no valid MegaTag2 pose is available.
     */
    public Pose getFieldPoseMT2() {
        if (!hasTarget()) return null;
        Pose3D botpose = latestResult.getBotpose_MT2();
        if (botpose == null) return null;
        // Limelight reports meters; Pedro Pathing works in inches.
        double xIn = botpose.getPosition().x * 39.3700787;
        double yIn = botpose.getPosition().y * 39.3700787;
        double headingRad = Math.toRadians(botpose.getOrientation().getYaw());
        return new Pose(xIn, yIn, headingRad, FTCCoordinates.INSTANCE)
                .getAsCoordinateSystem(PedroCoordinates.INSTANCE);
    }

    public Limelight3A getLimelight() {
        return limelight;
    }
}
