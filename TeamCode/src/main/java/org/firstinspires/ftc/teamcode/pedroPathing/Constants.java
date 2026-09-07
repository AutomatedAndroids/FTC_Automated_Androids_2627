package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Pedro Pathing configuration for this robot.
 *
 * Localization: goBILDA Pinpoint Odometry Computer (2 dead wheel pods + onboard IMU, I2C).
 * Drivetrain: mecanum.
 *
 * TUNING TODO (run the "Tuning" OpMode under the "Pedro Pathing" group on the Driver Station):
 *  - Set the correct pod type below (4-bar vs swingarm) to match your hardware.
 *  - Run "Offsets Tuner" to get forwardPodY / strafePodX, then hardcode them here.
 *  - Run "Localization Test" and confirm x/y/heading track real robot motion; flip
 *    forwardEncoderDirection/strafeEncoderDirection if a value counts down when it should count up.
 *  - Run the Automatic tuners (velocity, zero power acceleration) and copy their results into
 *    FollowerConstants below, then tune the PIDFs with the Manual tuners.
 * See https://pedropathing.com/docs/pathing/tuning/ for the full walkthrough.
 */
public class Constants {

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(11.0) // kg, set to your robot's actual mass
            .forwardZeroPowerAcceleration(-25.9346931313679598)
            .lateralZeroPowerAcceleration(-67.342491844080064)
            .translationalPIDFCoefficients(new PIDFCoefficients(
                    0.03,
                    0,
                    0,
                    0.015
            ))
            .translationalPIDFSwitch(4)
            .secondaryTranslationalPIDFCoefficients(new PIDFCoefficients(
                    0.4,
                    0,
                    0.005,
                    0.0006
            ))
            .headingPIDFCoefficients(new PIDFCoefficients(
                    0.8,
                    0,
                    0,
                    0.01
            ))
            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(
                    2.5,
                    0,
                    0.1,
                    0.0005
            ))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(
                    0.1,
                    0,
                    0.00035,
                    0.6,
                    0.015
            ))
            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(
                    0.02,
                    0,
                    0.000005,
                    0.6,
                    0.01
            ))
            .drivePIDFSwitch(15)
            .centripetalScaling(0.0005);

    // Drivetrain motor names must match the names configured on the Driver Station robot config.
    public static MecanumConstants driveConstants = new MecanumConstants()
            .leftFrontMotorName("leftFront")
            .leftRearMotorName("leftBack")
            .rightFrontMotorName("rightFront")
            .rightRearMotorName("rightBack")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(60.0) // in/s, replace with your Forward Velocity Tuner result
            .yVelocity(50.0); // in/s, replace with your Lateral Velocity Tuner result

    // goBILDA Pinpoint Odometry Computer configuration.
    // "pinpoint" must match the I2C device name in the Driver Station robot config
    // (wire it to any I2C port EXCEPT port 0, which is reserved for the hub's own IMU).
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .hardwareMapName("pinpoint")
            // Offsets (inches) from the robot's center of rotation to each pod, found via the
            // "Offsets Tuner" OpMode. Placeholder values below MUST be replaced for your robot.
            .forwardPodY(0.75)
            .strafePodX(-6.6)
            // Swap this to goBILDA_SWINGARM_POD if you're using the newer swingarm odometry pods
            // instead of the 4-bar pods.
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .pathConstraints(pathConstraints)
                .build();
    }
}
