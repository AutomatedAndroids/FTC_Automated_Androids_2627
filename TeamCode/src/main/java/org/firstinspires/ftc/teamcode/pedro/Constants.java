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

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("flmotor");
        c.frontRightName.set("frmotor");
        c.backLeftName.set("blmotor");
        c.backRightName.set("brmotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.709659366157111);
        c.yPodOffset.set(-5.352217907042016);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Replace this whole block with the output of the Foresight Tuner.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3168579203703306);
                Controller secondaryTranslationalForward = Controller.proportional(0.11707053497727324);
                Controller primaryTranslationalLateral = Controller.proportional(0.3920400797234169);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14484833395394223);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01664111915264529));
                c.brake.set(Controller.proportionalFeedforward(0.014144951279748498));

                c.headingFeedback.set(Controller.proportional(4.681781319007564));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04827525804204384, 0.0056879314087343235));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06163248024427606, 0.04731406096967603));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017055682325677864, 0.002389803793267666));

                c.maxAchievableForwardVelocity.set(55.29933810873964);
                c.maxAchievableStrafeVelocity.set(45.67111582776761);
                c.naturalForwardDeceleration.set(25.785870240444634);
                c.naturalStrafeDeceleration.set(40.82388655471553);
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
