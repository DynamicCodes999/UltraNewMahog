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
 *   1. Press start. Nothing moves until you press the dpad left/right or a bumper. That first
 *      press sends the servo to START_POS (0.5), so the turret can swing: keep hands and wires clear.
 *   2. Dpad left/right moves it a step, bumpers a tiny step.
 *   3. Straight forward: press A.
 *   4. A quarter turn (90 deg) to the left: press B. Or to the right: press X. Only one is needed.
 *   5. As far left as it can safely go: dpad up. As far right: dpad down. The turret never goes
 *      past these two, so leave a little slack in the wires.
 *   6. Copy the five numbers on the screen into RobotSettings.java.
 *
 * Y goes back to the saved forward position.
 */
@TeleOp(name = "TurretServoTune", group = "test")
public class TurretServoTune extends LinearOpMode {

    public static double START_POS = 0.5;
    public static double STEP = 0.01, FINE_STEP = 0.002;

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, "axon");
        Turret.configurePwm(servo);
        double pos = START_POS;
        boolean moving = false;   // nothing is sent to the servo until the first press
        double forward = Double.NaN, left90 = Double.NaN, right90 = Double.NaN;
        double leftStop = Double.NaN, rightStop = Double.NaN;

        while (opModeInInit()) {
            telemetry.addLine("Turret servo setup. Nothing moves until start and your first press.");
            telemetry.addData("First press sends it to", "%.3f", pos);
            telemetry.addLine("Make sure the turret can turn and the wires have slack.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            double step = 0;
            if (gamepad1.dpadLeftWasPressed()) step += STEP;
            if (gamepad1.dpadRightWasPressed()) step -= STEP;
            if (gamepad1.leftBumperWasPressed()) step += FINE_STEP;
            if (gamepad1.rightBumperWasPressed()) step -= FINE_STEP;
            // Read every button each loop, so a press before the first move isn't saved up for later.
            boolean a = gamepad1.aWasPressed(), b = gamepad1.bWasPressed(), x = gamepad1.xWasPressed();
            boolean y = gamepad1.yWasPressed(), up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();

            if (moving) {
                pos = Range.clip(pos + step, 0, 1);
                if (a) forward = pos;
                if (b) left90 = pos;
                if (x) right90 = pos;
                if (up) leftStop = pos;
                if (down) rightStop = pos;
                if (y && !Double.isNaN(forward)) pos = forward;
                servo.setPosition(pos);
            } else if (step != 0) {
                moving = true;   // the first press only goes to the start spot
                servo.setPosition(pos);
            }

            telemetry.addData("Servo position", !moving ? "not moved yet"
                    : String.format(Locale.US, "%.3f%s", pos, pos <= 0 || pos >= 1 ? " (end of the servo's travel)" : ""));
            telemetry.addLine("Dpad left/right step, bumpers tiny step. Y = back to forward.");
            telemetry.addLine("A = straight forward. B = straight left (or X = straight right).");
            telemetry.addLine("Dpad up = left stop. Dpad down = right stop.");
            telemetry.addLine();
            telemetry.addData("Forward (A)", saved(forward));
            telemetry.addData("Left 90 (B)", saved(left90));
            telemetry.addData("Right 90 (X)", saved(right90));
            telemetry.addData("Left stop (dpad up)", saved(leftStop));
            telemetry.addData("Right stop (dpad down)", saved(rightStop));

            // Servo travel for a quarter turn to the left, from whichever side was saved.
            double quarter = !Double.isNaN(left90) ? left90 - forward : forward - right90;
            boolean ready = !Double.isNaN(quarter) && Math.abs(quarter) > 0.01
                    && !Double.isNaN(leftStop) && !Double.isNaN(rightStop);
            telemetry.addLine();
            if (ready) {
                telemetry.addLine("Copy these into RobotSettings.java:");
                telemetry.addLine(String.format(Locale.US, "TURRET_FORWARD_POS = %.3f", forward));
                telemetry.addLine(String.format(Locale.US, "TURRET_RANGE_DEG = %.0f", 90.0 / Math.abs(quarter)));
                telemetry.addLine(String.format(Locale.US, "TURRET_DIRECTION = %.0f", Math.signum(quarter)));
                telemetry.addLine(String.format(Locale.US, "TURRET_LEFT_LIMIT_POS = %.3f", leftStop));
                telemetry.addLine(String.format(Locale.US, "TURRET_RIGHT_LIMIT_POS = %.3f", rightStop));
                if ((leftStop - forward) * quarter <= 0 || (rightStop - forward) * quarter >= 0) {
                    telemetry.addLine("CHECK: a stop is on the wrong side of forward. Save them again.");
                }
            } else {
                telemetry.addLine("Save forward, one quarter turn and both stops to get the numbers.");
            }
            telemetry.update();
        }
    }

    private static String saved(double pos) {
        return Double.isNaN(pos) ? "not saved" : String.format(Locale.US, "%.3f", pos);
    }
}
