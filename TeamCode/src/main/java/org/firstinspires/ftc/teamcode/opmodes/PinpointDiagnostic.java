package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Raw Pinpoint readout for debugging. Push the robot by hand and watch the encoder counts:
 * if a count never changes, that pod's cable or pod is the problem, not Pedro.
 * Press A to reset position and recalibrate the IMU (keep the robot still).
 */
@TeleOp(name = "Pinpoint Diagnostic", group = "Debug")
public class PinpointDiagnostic extends LinearOpMode {

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.resetPosAndIMU();

        while (!isStopRequested()) {
            pinpoint.update();
            if (gamepad1.a) {
                pinpoint.resetPosAndIMU();
            }

            telemetry.addData("status", pinpoint.getDeviceStatus());
            telemetry.addData("device version", pinpoint.getDeviceVersion());
            telemetry.addData("loop time (us)", pinpoint.getLoopTime());
            telemetry.addData("raw X encoder (forward pod)", pinpoint.getEncoderX());
            telemetry.addData("raw Y encoder (strafe pod)", pinpoint.getEncoderY());
            telemetry.addData("x (in)", "%.2f", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("y (in)", "%.2f", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("heading (deg)", "%.1f", pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.addLine("Push the robot: both raw encoders should change. A = reset.");
            telemetry.update();
        }
    }
}
