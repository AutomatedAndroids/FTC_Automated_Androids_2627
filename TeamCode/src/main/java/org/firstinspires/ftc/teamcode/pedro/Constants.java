package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Pedro Pathing 3 configuration for this robot.
 *
 * Localization: goBILDA Pinpoint Odometry Computer (2 dead wheel pods + onboard IMU, I2C).
 * Drivetrain: mecanum.
 * Path following: Foresight.
 *
 * TUNING TODO (Pedro 3 uses AutoTune, a webpage hosted on the robot):
 *  - Deploy, connect to the Robot Controller Wi-Fi and open http://192.168.43.1:10158
 *  - Run the procedures registered in Tuning.java in order: Mecanum Tuner, Pinpoint Tuner,
 *    Tests > Localization, Foresight Tuner, then Tests > Line/Curve to verify.
 *  - Each procedure ends with a "Java" tab: paste the generated config over the matching one below.
 *  - The ForesightConfig values below are the example values from the Pedro docs, NOT tuned for
 *    this robot. Run the Foresight Tuner before trusting any autonomous path.
 * See https://pedropathing.com/docs/pathing/tuning for the full walkthrough.
 */
public class Constants {

    // Drivetrain motor names must match the names configured on the Driver Station robot config.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("flmotor");
                c.backLeftName.set("blmotor");
                c.frontRightName.set("frmotor");
                c.backRightName.set("brmotor");
                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.manualBrakeMode.set(true);
            }
    );

    // goBILDA Pinpoint Odometry Computer configuration.
    // "pinpoint" must match the I2C device name in the Driver Station robot config
    // (wire it to any I2C port EXCEPT port 0, which is reserved for the hub's own IMU).
    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");
                // Offsets (inches) from the robot's center of rotation to each pod, found via the
                // "Pinpoint Tuner" AutoTune procedure. xPodOffset is the forward (X) pod's sideways
                // offset, yPodOffset is the strafe (Y) pod's forward offset (Pedro 2's forwardPodY /
                // strafePodX). Placeholder values below MUST be replaced for your robot.
                c.xPodOffset.set(0.75);
                c.yPodOffset.set(-6.6);
                // Swap this to goBILDA_SWINGARM_POD if you're using the newer swingarm odometry pods
                // instead of the 4-bar pods.
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            }
    );

    // Replace this whole block with the output of the Foresight Tuner.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3);
                Controller secondaryTranslationalForward = Controller.proportional(0.1);
                Controller primaryTranslationalLateral = Controller.proportional(0.3);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
                c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));

                c.headingFeedback.set(Controller.proportional(5.258721785960744));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));

                c.maxAchievableForwardVelocity.set(72.72923108818539);
                c.maxAchievableStrafeVelocity.set(52.34323936525474);
                c.naturalForwardDeceleration.set(85.01144677379789);
                c.naturalStrafeDeceleration.set(104.49787535782846);
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
