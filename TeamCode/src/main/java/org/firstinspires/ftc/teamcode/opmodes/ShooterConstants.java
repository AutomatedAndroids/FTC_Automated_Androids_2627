package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Shooter velocity PIDF, shared by the TeleOps and autos. Find values with the "Shooter PID Tuner"
 * OpMode, copy them in here, and set TUNED = true. While TUNED is false the motor keeps the SDK's
 * default velocity PIDF.
 */
public class ShooterConstants {
    public static final boolean TUNED = false;
    public static final double P = 10.0;
    public static final double I = 3.0;
    public static final double D = 0.0;
    public static final double F = 0.0;

    /** Puts the shooter in velocity mode and applies the tuned PIDF (if TUNED). */
    public static void apply(DcMotorEx shooter) {
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (TUNED) shooter.setVelocityPIDFCoefficients(P, I, D, F);
    }
}
