package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;

import java.util.Locale;

/**
 * Sets up the turret servo ("axon", Axon in regular servo mode). No driving, no camera.
 *
 *   1. Press start. The servo goes to the start position (SERVO_FORWARD_POS if it's set, else 0.5).
 *      Watch the wires: stop the OpMode if it heads somewhere bad.
 *   2. Dpad left/right moves it a step (bumpers for tiny steps) until the turret points straight
 *      forward. Press A to save that as forward.
 *   3. Move it until the turret points straight LEFT (a quarter turn, 90 deg). Press B.
 *   4. Copy the three numbers on the screen into Turret.java.
 *
 * Y goes back to the saved forward position.
 */
@TeleOp(name = "TurretServoTune", group = "test")
public class TurretServoTune extends LinearOpMode {

    public static double STEP = 0.01, FINE_STEP = 0.002;

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, "axon");
        Turret.configurePwm(servo);
        double pos = Turret.isServoSetUp() ? Turret.SERVO_FORWARD_POS : 0.5;
        double forward = Double.NaN, left90 = Double.NaN;

        while (opModeInInit()) {
            telemetry.addLine("Turret servo setup. Nothing moves until start.");
            telemetry.addData("At start it goes to", "%.3f", pos);
            telemetry.addLine("Make sure the turret can turn and the wires have slack.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            if (gamepad1.dpadLeftWasPressed()) pos += STEP;
            if (gamepad1.dpadRightWasPressed()) pos -= STEP;
            if (gamepad1.leftBumperWasPressed()) pos += FINE_STEP;
            if (gamepad1.rightBumperWasPressed()) pos -= FINE_STEP;
            if (gamepad1.aWasPressed()) forward = pos;
            if (gamepad1.bWasPressed()) left90 = pos;
            if (gamepad1.yWasPressed() && !Double.isNaN(forward)) pos = forward;
            pos = Range.clip(pos, 0, 1);
            servo.setPosition(pos);

            telemetry.addData("Servo position", "%.3f%s", pos,
                    pos > Math.max(Turret.LEFT_LIMIT_POS, Turret.RIGHT_LIMIT_POS) || pos < Math.min(Turret.LEFT_LIMIT_POS, Turret.RIGHT_LIMIT_POS)
                            ? " (past a stop, careful)" : "");
            telemetry.addLine("Dpad L/R step, bumpers tiny step.");
            telemetry.addLine("A = it points straight forward now. B = it points straight left now. Y = back to forward.");
            telemetry.addLine();
            telemetry.addData("Forward (A)", Double.isNaN(forward) ? "not saved" : String.format(Locale.US, "%.3f", forward));
            telemetry.addData("Left 90 (B)", Double.isNaN(left90) ? "not saved" : String.format(Locale.US, "%.3f", left90));
            if (!Double.isNaN(forward) && !Double.isNaN(left90) && Math.abs(left90 - forward) > 0.01) {
                double range = 90.0 / Math.abs(left90 - forward);
                double dir = Math.signum(left90 - forward);
                telemetry.addLine();
                telemetry.addLine("Copy these into Turret.java:");
                telemetry.addLine(String.format(Locale.US, "SERVO_FORWARD_POS = %.3f", forward));
                telemetry.addLine(String.format(Locale.US, "SERVO_RANGE_DEG = %.0f", range));
                telemetry.addLine(String.format(Locale.US, "SERVO_DIRECTION = %.0f", dir));
                telemetry.addLine(String.format(Locale.US, "Limits now: left stop %.3f = %.0f deg, right stop %.3f = %.0f deg.",
                        Turret.LEFT_LIMIT_POS, (Turret.LEFT_LIMIT_POS - forward) * range * dir,
                        Turret.RIGHT_LIMIT_POS, (Turret.RIGHT_LIMIT_POS - forward) * range * dir));
            }
            telemetry.update();
        }
    }
}
