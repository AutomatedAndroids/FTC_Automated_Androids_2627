package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

/**
 * Hands the robot's field pose from autonomous to TeleOp. Static fields survive between OpModes
 * as long as the Robot Controller app isn't restarted, so autos write here every loop and TeleOp
 * reads it on init.
 */
public class PoseStorage {
    /** Last pose written by an autonomous, or null if no auto has run since the app started. */
    public static Pose pose = null;
}
