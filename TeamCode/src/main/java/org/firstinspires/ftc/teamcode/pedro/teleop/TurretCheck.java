package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;

/**
 * Checks the turret's encoder and direction settings before any tracking. No driving, no camera.
 *
 * Part 1 (INIT, servo off): turn the turret by hand and watch the angle.
 *   Turning left (counter-clockwise from above) should make the angle go up.
 *   A quarter turn should read about 90.
 *
 * Part 2 (after start): hold dpad left or right for a slow push that way. It stops by itself
 * 30 deg from where it started. The screen says whether the turret and the angle went the right
 * way, and which setting to flip if not.
 */
@TeleOp(name = "TurretCheck", group = "test")
public class TurretCheck extends LinearOpMode {

    public static double PUSH_POWER = 0.2;
    public static double PUSH_LIMIT_DEG = 30;

    private AnalogInput encoder;
    private double lastRaw = Double.NaN, servoTotal = 0;

    @Override
    public void runOpMode() {
        CRServo servo = hardwareMap.get(CRServo.class, "axon");
        servo.setPower(0);
        try { encoder = hardwareMap.get(AnalogInput.class, "turretEncoder"); } catch (Exception e) { encoder = null; }

        while (opModeInInit()) {
            servo.setPower(0);
            double angle = readAngle();
            telemetry.addLine("Turret check, part 1. The servo is off: turn the turret by hand.");
            telemetry.addLine();
            if (encoder == null) {
                telemetry.addLine("NO \"turretEncoder\" IN THE CONFIG. Add it as an Analog Input, then restart.");
            } else {
                telemetry.addData("Turret angle", "%.1f deg (+ is left)", angle);
                telemetry.addData("Encoder", "%.3f V of %.2f V", encoder.getVoltage(), encoder.getMaxVoltage());
                telemetry.addLine();
                telemetry.addLine("Turn it LEFT: the angle should go UP.");
                telemetry.addLine("A quarter turn should read about 90.");
                telemetry.addLine("The voltage should change smoothly as it turns.");
            }
            telemetry.addLine();
            telemetry.addData("Settings now", "ENCODER_DIRECTION %.0f, TRACK_DIRECTION %.0f, gear ratio %.2f",
                    Turret.ENCODER_DIRECTION, Turret.TRACK_DIRECTION, Turret.SERVO_TURNS_PER_TURRET_TURN);
            telemetry.addLine("Point it straight forward, then press start for part 2.");
            telemetry.update();
        }
        if (isStopRequested() || encoder == null) return;

        // Part 2: count from where it is now.
        lastRaw = Double.NaN;
        servoTotal = 0;
        readAngle();
        double startAngle = 0;
        int pushDir = 0;           // +1 left, -1 right
        String result = "Hold dpad left or right for a slow push.";
        while (opModeIsActive()) {
            double angle = readAngle();
            int want = gamepad1.dpad_left ? 1 : gamepad1.dpad_right ? -1 : 0;
            if (want != pushDir) {
                pushDir = want;
                startAngle = angle;
            }
            double moved = angle - startAngle;
            double power = 0;
            if (pushDir != 0) {
                if (Math.abs(moved) < PUSH_LIMIT_DEG) {
                    // Same sign rule as Turret: TRACK_DIRECTION * power < 0 means turning left.
                    power = -pushDir * PUSH_POWER / Turret.TRACK_DIRECTION;
                } else {
                    result = String.format(java.util.Locale.US, "Stopped after %.0f deg. Let go of the dpad.", Math.abs(moved));
                }
                String side = pushDir > 0 ? "LEFT" : "RIGHT";
                if (Math.abs(moved) > 5) {
                    boolean angleRight = Math.signum(moved) == pushDir;
                    result = "Pushed " + side + ". The angle went " + (moved > 0 ? "UP" : "DOWN")
                            + (angleRight ? " (right for the push)." : " (WRONG for the push).")
                            + " Did the turret physically turn " + side + "?";
                }
            }
            servo.setPower(power);

            telemetry.addLine("Turret check, part 2. Hold dpad left or right for a slow push.");
            telemetry.addLine();
            telemetry.addData("Turret angle", "%.1f deg (+ is left)", angle);
            telemetry.addData("Moved this push", "%.1f deg", moved);
            telemetry.addData("Result", result);
            telemetry.addLine();
            telemetry.addLine("Turret turned the WRONG way physically: flip TRACK_DIRECTION.");
            telemetry.addLine("Turret turned the right way, but the angle says WRONG: flip ENCODER_DIRECTION.");
            telemetry.addLine("Both wrong: flip both.");
            telemetry.update();
        }
        servo.setPower(0);
    }

    /** Same math as Turret: unwrap the 0 to 360 servo reading, then direction and gear ratio. */
    private double readAngle() {
        if (encoder == null) return 0;
        double raw = encoder.getVoltage() / encoder.getMaxVoltage() * 360.0;
        if (!Double.isNaN(lastRaw)) {
            double d = raw - lastRaw;
            if (d > 180) d -= 360;
            if (d < -180) d += 360;
            servoTotal += d;
        }
        lastRaw = raw;
        return Turret.ENCODER_DIRECTION * servoTotal / Turret.SERVO_TURNS_PER_TURRET_TURN;
    }
}
