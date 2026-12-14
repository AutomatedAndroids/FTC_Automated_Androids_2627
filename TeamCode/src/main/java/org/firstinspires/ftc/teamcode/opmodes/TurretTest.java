package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Turret test: moves the turret motor between two short, fixed encoder positions that can be
 * adjusted live. The robot doesn't drive.
 *
 * SETUP: put the turret motor's Driver Station config name in TURRET_MOTOR_NAME below.
 * The encoder is zeroed at INIT, so center the turret by hand before pressing INIT.
 *
 * Gamepad 1:
 *   A              go to position 1
 *   B              go to position 2
 *   D-pad right/left  move the selected position (the last one you went to) by the step size;
 *                     the turret follows live
 *   RB / LB        step size up / down (1, 5, 20 ticks)
 *   Y              re-zero the encoder at the turret's current spot
 *   X              stop / release the motor (go to A or B to resume)
 *
 * Positions are clamped to +/- MAX_TICKS so an edit can't drive the turret into its hard stop.
 * Copy the final positions from telemetry into POSITION_1/POSITION_2.
 */
@TeleOp(name = "Turret Test", group = "Debug")
public class TurretTest extends LinearOpMode {

    /** Driver Station config name of the turret motor. FILL THIS IN. */
    public static final String TURRET_MOTOR_NAME = "turret";

    // Starting positions, in encoder ticks from the zero set at INIT.
    public static final int POSITION_1 = -100;
    public static final int POSITION_2 = 100;
    /** Edits can't push either position past this many ticks from zero. */
    public static final int MAX_TICKS = 1000;
    /** Motor power cap while moving. Kept low because the travel is short. */
    public static final double POWER = 0.3;

    private static final int[] STEPS = {1, 5, 20};

    @Override
    public void runOpMode() {
        if (TURRET_MOTOR_NAME.isEmpty()) {
            telemetry.addLine("Set TURRET_MOTOR_NAME in TurretTest.java to the turret motor's config name.");
            telemetry.update();
            waitForStart();
            return;
        }

        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        resetEncoder(turret);

        GamepadEx pad = new GamepadEx(gamepad1);
        int[] positions = {POSITION_1, POSITION_2};
        int selected = 0;
        int stepIndex = 1;
        boolean active = false;

        telemetry.addLine("Center the turret by hand, then press START. A/B = positions.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            pad.readButtons();

            if (pad.wasJustPressed(GamepadKeys.Button.A)) {
                selected = 0;
                active = true;
            }
            if (pad.wasJustPressed(GamepadKeys.Button.B)) {
                selected = 1;
                active = true;
            }
            if (pad.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
                stepIndex = Math.min(STEPS.length - 1, stepIndex + 1);
            }
            if (pad.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) {
                stepIndex = Math.max(0, stepIndex - 1);
            }
            if (pad.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
                positions[selected] = clamp(positions[selected] + STEPS[stepIndex]);
            }
            if (pad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
                positions[selected] = clamp(positions[selected] - STEPS[stepIndex]);
            }
            if (pad.wasJustPressed(GamepadKeys.Button.Y)) {
                resetEncoder(turret);
                active = false;
            }
            if (pad.wasJustPressed(GamepadKeys.Button.X)) {
                turret.setPower(0);
                turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                active = false;
            }

            if (active) {
                // Target must be set before switching to RUN_TO_POSITION.
                turret.setTargetPosition(positions[selected]);
                turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                turret.setPower(POWER);
            }

            telemetry.addData("state", active ? "going to position " + (selected + 1) : "stopped");
            telemetry.addData("current ticks", turret.getCurrentPosition());
            telemetry.addData((selected == 0 ? "> " : "  ") + "position 1 (A)", positions[0]);
            telemetry.addData((selected == 1 ? "> " : "  ") + "position 2 (B)", positions[1]);
            telemetry.addData("step (RB/LB)", STEPS[stepIndex] + " ticks");
            telemetry.addData("motor busy", turret.isBusy());
            telemetry.addLine("D-pad L/R edits the selected position. Y = re-zero, X = stop.");
            telemetry.update();
        }

        turret.setPower(0);
    }

    private static void resetEncoder(DcMotorEx turret) {
        turret.setPower(0);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private static int clamp(int ticks) {
        return Math.max(-MAX_TICKS, Math.min(MAX_TICKS, ticks));
    }
}
