package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Live velocity PIDF tuner for the "shoot" motor. The robot doesn't drive in this OpMode.
 *
 * Gamepad 1:
 *   A            shooter on/off at the target RPM
 *   Y            step test on/off: target alternates between target and (target - step drop)
 *                every STEP_PERIOD_S so you can watch the response over and over
 *   hold X       measure F: runs full power, then sets F = 32767 / max ticks per second
 *   hold B       fire balls: runs intake + feeder (only while the shooter is on) and measures the
 *                RPM dip and how long the shooter takes to recover after each ball
 *   D-pad up/dn  select which value to change
 *   D-pad l/r    decrease / increase the selected value
 *   RB / LB      increment x10 / /10
 *
 * Suggested order: hold X to set F, zero I and D, raise P until it reaches the target quickly,
 * back off if it overshoots or oscillates, then add a little I only if it settles below target.
 * Finish by holding B with balls loaded: a good tune has a small dip and a fast recovery.
 * Copy the final P/I/D/F into ShooterConstants and set TUNED = true.
 */
@TeleOp(name = "Shooter PID Tuner", group = "Debug")
public class ShooterPidTuner extends LinearOpMode {

    // goBILDA 5202 motor encoder: 28 ticks per motor revolution.
    public static final double TICKS_PER_REV = 28;
    public static final double STEP_PERIOD_S = 3.0;
    public static final double SETTLE_BAND_RPM = 50;
    public static final double SETTLE_HOLD_S = 0.3;

    private static final String[] NAMES = {"P", "I", "D", "F", "target rpm", "step drop rpm"};

    @Override
    public void runOpMode() {
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shoot");
        ShooterConstants.apply(shooter);
        // Same feed path as RobotTeleop, so B fires real balls through the shooter.
        DcMotor feed = hardwareMap.get(DcMotor.class, "feed");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        PIDFCoefficients start = shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);

        // P, I, D, F, target rpm, step drop rpm
        double[] values = {start.p, start.i, start.d, start.f, 2600, 500};
        double[] increments = {1, 0.1, 0.1, 0.1, 50, 50};
        int selected = 0;

        GamepadEx pad = new GamepadEx(gamepad1);
        boolean running = false;
        boolean stepTest = false;
        boolean high = true;
        double maxTicksPerSecond = 0;

        ElapsedTime stepTimer = new ElapsedTime();
        // Step response measurements, reset whenever the target changes.
        ElapsedTime responseTimer = new ElapsedTime();
        ElapsedTime inBandTimer = new ElapsedTime();
        double peakRpm = 0;
        double settleTime = -1;
        double lastTarget = -1;
        // Load test (hold B): lowest RPM while feeding, and time to get back in band after a dip.
        double loadMinRpm = Double.NaN;
        boolean dipping = false;
        ElapsedTime dipTimer = new ElapsedTime();
        double lastRecoveryS = -1;

        telemetry.addLine("Shooter PID Tuner ready. A = shooter on/off, see file header for controls.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            pad.readButtons();

            if (pad.wasJustPressed(GamepadKeys.Button.DPAD_UP)) selected = (selected + NAMES.length - 1) % NAMES.length;
            if (pad.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) selected = (selected + 1) % NAMES.length;
            if (pad.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) increments[selected] *= 10;
            if (pad.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) increments[selected] /= 10;

            boolean pidChanged = false;
            if (pad.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) {
                values[selected] += increments[selected];
                pidChanged = selected <= 3;
            }
            if (pad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
                values[selected] = Math.max(0, values[selected] - increments[selected]);
                pidChanged = selected <= 3;
            }

            if (pad.wasJustPressed(GamepadKeys.Button.A)) running = !running;
            if (pad.wasJustPressed(GamepadKeys.Button.Y)) {
                stepTest = !stepTest;
                high = true;
                stepTimer.reset();
            }

            double velocity = shooter.getVelocity();
            double rpm = velocity / TICKS_PER_REV * 60.0;

            boolean feeding = pad.getButton(GamepadKeys.Button.B) && running
                    && !pad.getButton(GamepadKeys.Button.X);
            feed.setPower(feeding ? 1 : 0);
            intake.setPower(feeding ? 1 : 0);
            if (feeding && pad.wasJustPressed(GamepadKeys.Button.B)) loadMinRpm = rpm;
            if (feeding) loadMinRpm = Math.min(loadMinRpm, rpm);
            // A dip only counts if it starts while feeding, so spin-up isn't measured as recovery.
            boolean belowBand = lastTarget > 0 && rpm < lastTarget - SETTLE_BAND_RPM;
            if (feeding && belowBand && !dipping) {
                dipping = true;
                dipTimer.reset();
            } else if (dipping && !belowBand) {
                dipping = false;
                lastRecoveryS = dipTimer.seconds();
            }

            if (pad.getButton(GamepadKeys.Button.X)) {
                // Open-loop full power to find the motor's top speed for the feedforward.
                shooter.setPower(1);
                maxTicksPerSecond = Math.max(maxTicksPerSecond, velocity);
            } else {
                if (pad.wasJustReleased(GamepadKeys.Button.X) && maxTicksPerSecond > 0) {
                    values[3] = 32767 / maxTicksPerSecond;
                    pidChanged = true;
                }
                if (pidChanged) {
                    shooter.setVelocityPIDFCoefficients(values[0], values[1], values[2], values[3]);
                }

                if (stepTest && stepTimer.seconds() >= STEP_PERIOD_S) {
                    high = !high;
                    stepTimer.reset();
                }
                double target = !running ? 0
                        : (stepTest && !high) ? Math.max(0, values[4] - values[5]) : values[4];
                shooter.setVelocity(target / 60.0 * TICKS_PER_REV);

                if (target != lastTarget) {
                    lastTarget = target;
                    responseTimer.reset();
                    inBandTimer.reset();
                    peakRpm = rpm;
                    settleTime = -1;
                }
                peakRpm = target >= rpm ? Math.max(peakRpm, rpm) : Math.min(peakRpm, rpm);
                if (Math.abs(rpm - target) > SETTLE_BAND_RPM) inBandTimer.reset();
                if (settleTime < 0 && inBandTimer.seconds() >= SETTLE_HOLD_S) {
                    settleTime = responseTimer.seconds() - SETTLE_HOLD_S;
                }
            }

            telemetry.addData("shooter", pad.getButton(GamepadKeys.Button.X) ? "FULL POWER (measuring F)"
                    : running ? (stepTest ? "step test" : "on") : "off");
            telemetry.addData("target rpm", "%.0f", lastTarget);
            telemetry.addData("actual rpm", "%.0f", rpm);
            telemetry.addData("error rpm", "%.0f", lastTarget - rpm);
            telemetry.addData("peak since target change", "%.0f (overshoot %.0f)", peakRpm, peakRpm - lastTarget);
            telemetry.addData("settle time (+/-" + (int) SETTLE_BAND_RPM + " rpm)",
                    settleTime < 0 ? "not settled" : String.format("%.2f s", settleTime));
            telemetry.addData("feeding (hold B)", feeding);
            if (!Double.isNaN(loadMinRpm)) {
                telemetry.addData("load dip", "min %.0f rpm (%.0f below target)",
                        loadMinRpm, lastTarget - loadMinRpm);
            }
            telemetry.addData("recovery after ball",
                    dipping ? "recovering..." : lastRecoveryS < 0 ? "-" : String.format("%.2f s", lastRecoveryS));
            if (maxTicksPerSecond > 0) {
                telemetry.addData("measured max rpm", "%.0f", maxTicksPerSecond / TICKS_PER_REV * 60.0);
            }
            telemetry.addLine();
            for (int i = 0; i < NAMES.length; i++) {
                telemetry.addData((i == selected ? "> " : "  ") + NAMES[i],
                        "%.4f   (step %.4f)", values[i], increments[i]);
            }
            telemetry.addLine();
            telemetry.addLine(String.format("ShooterConstants: P=%.4f I=%.4f D=%.4f F=%.4f",
                    values[0], values[1], values[2], values[3]));
            telemetry.update();
        }

        shooter.setPower(0);
        feed.setPower(0);
        intake.setPower(0);
    }
}
