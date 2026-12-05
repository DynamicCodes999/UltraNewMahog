package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

/**
 * Finds the positions for the garden plow servo ("plow" in the config). No driving, no camera.
 *
 *   1. Press start. The servo doesn't move until you press a dpad or bumper. The first press
 *      sends it to START_POS, so hold the plow clear the first time.
 *   2. Dpad up/down moves it a step, bumpers a tiny step.
 *   3. When the plow is where you want it UP (stowed), press Y. Where you want it DOWN (plowing),
 *      press A.
 *   4. X jumps to the saved up spot, B to the saved down spot, to check them.
 *   5. Copy the numbers on the screen into Plow.java (UP_POS and DOWN_POS).
 */
@TeleOp(name = "PlowServoTune", group = "test")
public class PlowServoTune extends LinearOpMode {

    public static double START_POS = 0.5;
    public static double STEP = 0.01, FINE_STEP = 0.002;

    @Override
    public void runOpMode() {
        Servo plow;
        try {
            plow = hardwareMap.get(Servo.class, "plow");
        } catch (Exception e) {
            while (opModeInInit()) {
                telemetry.addLine("No servo called \"plow\" in the driver hub config.");
                telemetry.update();
            }
            return;
        }

        double pos = START_POS;
        double up = Double.NaN, down = Double.NaN;
        boolean moving = false;   // nothing is sent to the servo until the first press

        while (opModeInInit()) {
            telemetry.addLine("Plow servo setup. Nothing moves until start and your first press.");
            telemetry.addData("First press sends it to", "%.3f", pos);
            telemetry.update();
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            boolean press = false;
            if (gamepad1.dpadUpWasPressed()) { pos += STEP; press = true; }
            if (gamepad1.dpadDownWasPressed()) { pos -= STEP; press = true; }
            if (gamepad1.rightBumperWasPressed()) { pos += FINE_STEP; press = true; }
            if (gamepad1.leftBumperWasPressed()) { pos -= FINE_STEP; press = true; }
            if (gamepad1.yWasPressed()) up = pos;
            if (gamepad1.aWasPressed()) down = pos;
            if (gamepad1.xWasPressed() && !Double.isNaN(up)) { pos = up; press = true; }
            if (gamepad1.bWasPressed() && !Double.isNaN(down)) { pos = down; press = true; }
            if (press && !moving) { moving = true; pos = START_POS; }   // first press: just go to the start spot
            pos = Range.clip(pos, 0, 1);
            if (moving) plow.setPosition(pos);

            telemetry.addData("Plow position", moving ? String.format(Locale.US, "%.3f", pos) : "not moved yet");
            telemetry.addLine("Dpad up/down step, bumpers tiny step (right +, left -).");
            telemetry.addLine("Y = save as UP. A = save as DOWN. X = go to up. B = go to down.");
            telemetry.addLine();
            telemetry.addData("Up (Y)", Double.isNaN(up) ? "not saved" : String.format(Locale.US, "%.3f", up));
            telemetry.addData("Down (A)", Double.isNaN(down) ? "not saved" : String.format(Locale.US, "%.3f", down));
            if (!Double.isNaN(up) && !Double.isNaN(down)) {
                telemetry.addLine();
                telemetry.addLine("Copy these into the code:");
                telemetry.addLine(String.format(Locale.US, "Plow.UP_POS = %.3f", up));
                telemetry.addLine(String.format(Locale.US, "Plow.DOWN_POS = %.3f", down));
            }
            telemetry.update();
        }
    }
}
