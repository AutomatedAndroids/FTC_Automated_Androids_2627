package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.vision.LimelightAprilTagSubsystem;

@TeleOp(name = "Turret Aiming Test", group = "Debug")
public class TurretAimTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setPIDFCoefficients(DcMotor.RunMode.RUN_TO_POSITION, new PIDFCoefficients(1.0, 0.0, 1.0, 0.0));
        LimelightAprilTagSubsystem limelight = new LimelightAprilTagSubsystem(hardwareMap);
        double target_yaw = 0.0;
        while (opModeIsActive()) {
            limelight.update();
            if (limelight.canSeeTag(42)) {
                target_yaw = LimelightAprilTagSubsystem.getTagAngleYaw(limelight.getTag(42));
                if (target_yaw < 0.0) { target_yaw += 2.0 * Math.PI; }
                if (target_yaw > 0.0) { target_yaw += 2.0 * Math.PI; }
                turret.setTargetPosition((int) (target_yaw / 2.0 / Math.PI * 2786));
            }
        }
    }
}
