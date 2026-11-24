package org.firstinspires.ftc.teamcode.pedro.teleop;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Mechanism test teleop (gamepad 1):
 *   Sticks             drive / strafe / turn
 *   Dpad L/R (tap)     turret small step; turret stays locked otherwise
 *   Right bumper       intake toggle (feeder runs slow to stage balls)
 *   Left trigger       launch sequence toggle: gate closes, launcher spins up,
 *                      gate opens by itself once the launcher is at speed
 *   Y (tap)            gate open / closed (manual test)
 *   Dpad up/down (tap) gate tuning: nudge the CURRENT gate position (hold or open) by a tiny step
 *   Hold X             intake only
 *   Hold B             feeder only
 *   Hold A             launcher only
 *   Hold left bumper   eject ("poop"): intake + feeder backwards
 */
@TeleOp(name = "drivetest")
public class drivetest extends LinearOpMode {

    private DcMotor rightFront, rightBack, leftBack, leftFront;

    // Turret: Axon servo in continuous mode ("turretspin" in the hub config)
    private CRServo turretSpin;
    private static final double TURRET_POWER = 0.3;      // nudge speed
    private static final double TURRET_NUDGE_SEC = 0.1;  // how long each tap spins (bigger = bigger step)
    private double turretDirection = 0;                  // -1 left, +1 right, 0 stopped
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private final ElapsedTime turretTimer = new ElapsedTime();

    // Turret lock: keep the turret still while driving (only the dpad moves it).
    // With the Axon encoder ("turretEncoder" analog input) it actively holds its angle.
    // Without it, it sends "stop" + TURRET_STOP_TRIM (tune trim if the turret creeps).
    private AnalogInput turretEncoder;                   // null if not plugged in/configured
    private static final double TURRET_STOP_TRIM = 0.0;  // tiny +/- power to cancel creep (no encoder)
    private static final double TURRET_HOLD_KP = 0.01;   // hold strength, power per degree
    private static final double TURRET_HOLD_KS = 0.04;   // min power to move
    private static final double TURRET_HOLD_DEADBAND = 1.0; // degrees
    private static final double TURRET_HOLD_MAX = 0.4;
    private static final double TURRET_HOLD_DIRECTION = 1.0; // flip to -1 if the hold pushes the wrong way
    private double turretAngle = 0, turretLastRaw = Double.NaN, turretHoldAngle = 0;
    private boolean turretHoldBroken = false;

    // Intake: goBILDA 1150 RPM motor ("intake"), reversed, speed-controlled (needs encoder cable)
    private DcMotorEx intakeMotor;
    private static final double INTAKE_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double INTAKE_RPM = 350;             // intake speed
    private static final double INTAKE_TICKS_PER_SEC = INTAKE_RPM * INTAKE_TICKS_PER_REV / 60.0;
    private static final double INTAKE_SPEED = 1.0;           // 1.0 = run at INTAKE_RPM
    // Eject ("poop"): intake + feeder backwards at the same speed as the intake
    private static final double EJECT_POWER = 1.0;            // 1.0 = INTAKE_RPM in reverse
    private boolean intaking = false;
    private boolean lastRightBumper = false;

    // Feeder: goBILDA 1150 RPM motor ("feeder"). Runs slow while intaking so the
    // first ball rides up and sits under the gate; full speed during spin-up.
    private DcMotorEx feederMotor;
    private static final double FEEDER_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double FEEDER_INTAKE_RPM = 150;      // slow "stage the balls" speed (was 100, +50%)
    private static final double FEEDER_INTAKE_TICKS_PER_SEC = FEEDER_INTAKE_RPM * FEEDER_TICKS_PER_REV / 60.0;

    // Launcher ("launcher"): goBILDA 6000 RPM motor (5203 1:1, 28 ticks/rev), velocity control.
    // Left trigger toggles the launch sequence: launcher, feeder and intake all start
    // together while the gate holds the balls; the gate opens once the launcher is at speed.
    private DcMotorEx launcherMotor;
    private static final double LAUNCHER_TICKS_PER_REV = 28;  // goBILDA 6000 RPM
    private static final double LAUNCHER_TARGET_RPM = 2450;
    private static final double LAUNCHER_TOLERANCE_RPM = 150; // "at speed" window
    // PIDF for the launcher velocity loop. F = 32767 / max ticks/sec (6000 RPM = 2800 t/s) ~= 11.7
    // P was 10: too weak, launcher recovered slowly after each ball. Raise if still slow,
    // lower if the RPM oscillates/overshoots.
    private static final double LAUNCHER_P = 65.0; //60
    private static final double LAUNCHER_I = 0.0;
    private static final double LAUNCHER_D = 0.0;
    private static final double LAUNCHER_F = 11.7;
    private static final double SPINUP_FEEDER_POWER = 1.0;
    private static final double SPINUP_INTAKE_POWER = 1.0; // 1.0 = INTAKE_RPM
    // Fast recovery: whenever the launcher is this far below target, give it full power
    // instead of waiting on the PIDF, so it gets back to speed between balls quicker.
    private static final double BOOST_BELOW_RPM = 100;
    private boolean launching = false;
    private boolean lastLeftTrigger = false;

    // Gate ("gate" in the hub config): regular position servo, a small stick that blocks
    // the balls from going up into the launcher/turret.
    // TUNE on the robot: Y flips hold/open, dpad up/down nudges whichever one it's at by
    // GATE_STEP. Telemetry shows both numbers: copy them into GATE_HOLD_POS / GATE_OPEN_POS.
    private Servo gate;                                        // null if not in the config
    private static final double GATE_HOLD_POS = 0.50;          // stick up: balls can't pass
    private static final double GATE_OPEN_POS = 0.515;         // was 0.62, then 0.53: both went too far
    private static final double GATE_STEP = 0.01;              // one dpad tap (~2-3 deg); hold dpad to keep going
    private static final double GATE_REPEAT_SEC = 0.2;         // while dpad is held, one more step this often
    private final ElapsedTime gateRepeatTimer = new ElapsedTime();
    private int gateTaps = 0;                                  // shows in telemetry: proves the dpad is read
    private double gateHoldPos = GATE_HOLD_POS, gateOpenPos = GATE_OPEN_POS;   // live-tuned copies
    private boolean lastDpadUp = false, lastDpadDown = false;
    private static final int GATE_AT_SPEED_LOOPS = 3;          // launcher must be at speed this many loops in a row
    private boolean gateOpen = false;
    private boolean gateOpenedThisLaunch = false;              // auto-open happens once per launch
    private int atSpeedLoops = 0;
    private boolean lastY = false;

    @Override
    public void runOpMode() {
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        turretSpin = hardwareMap.get(CRServo.class, "axon");
        try {
            turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");
        } catch (Exception e) {
            turretEncoder = null;
        }
        try {
            gate = hardwareMap.get(Servo.class, "gate");
            gate.setPosition(GATE_HOLD_POS);                    // start closed
        } catch (Exception e) {
            gate = null;
        }
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needs encoder cable plugged in

        feederMotor = hardwareMap.get(DcMotorEx.class, "feeder");
        feederMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        feederMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        feederMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needs encoder cable plugged in
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcherMotor = hardwareMap.get(DcMotorEx.class, "launcher");
        launcherMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        launcherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needs encoder cable plugged in
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down
        launcherMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

        leftBack.setDirection(DcMotor.Direction.REVERSE);
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine(gate == null ? "Ready. (no \"gate\" servo in the config: gate code is off)" : "Ready.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double x = Math.pow(gamepad1.left_stick_x, 3);   // strafe
            double y = -Math.pow(gamepad1.left_stick_y, 3);  // forward / back
            double rz = Math.pow(gamepad1.right_stick_x, 3); // turn

            leftBack.setPower((y - x) + rz);
            leftFront.setPower(y + x + rz);
            rightBack.setPower((y + x) - rz);
            rightFront.setPower((y - x) - rz);

            // Turret: each tap of dpad left/right spins it a small step, then stops
            boolean dpadLeft = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean dpadRight = gamepad1.dpad_right || gamepad2.dpad_right;
            if (dpadLeft && !lastDpadLeft) {
                turretDirection = -1;
                turretTimer.reset();
            } else if (dpadRight && !lastDpadRight) {
                turretDirection = 1;
                turretTimer.reset();
            }
            lastDpadLeft = dpadLeft;
            lastDpadRight = dpadRight;

            if (turretTimer.seconds() > TURRET_NUDGE_SEC) {
                turretDirection = 0; // step finished
            }

            // Read encoder angle (servo degrees, unwrapped) if we have one
            if (turretEncoder != null) {
                double raw = turretEncoder.getVoltage() / turretEncoder.getMaxVoltage() * 360.0;
                if (!Double.isNaN(turretLastRaw)) {
                    double d = raw - turretLastRaw;
                    if (d > 180) d -= 360;
                    if (d < -180) d += 360;
                    turretAngle += d;
                }
                turretLastRaw = raw;
            }

            double turretPower;
            if (turretDirection != 0) {
                turretPower = turretDirection * TURRET_POWER;   // dpad step
                turretHoldAngle = turretAngle;                  // hold wherever the step ends
                turretHoldBroken = false;
            } else if (turretEncoder != null && !turretHoldBroken) {
                // Locked: push back toward the hold angle if driving knocks it
                double err = turretHoldAngle - turretAngle;
                if (Math.abs(err) > 30) {
                    turretHoldBroken = true;                    // wrong direction: stop, don't spin away
                    turretPower = 0;
                } else if (Math.abs(err) <= TURRET_HOLD_DEADBAND) {
                    turretPower = 0;
                } else {
                    turretPower = TURRET_HOLD_DIRECTION * Range.clip(
                            TURRET_HOLD_KP * err + TURRET_HOLD_KS * Math.signum(err),
                            -TURRET_HOLD_MAX, TURRET_HOLD_MAX);
                }
            } else {
                turretPower = TURRET_STOP_TRIM;                 // no encoder: just stop
            }
            turretSpin.setPower(turretPower);

            // Intake: press right bumper to toggle
            if (gamepad1.right_bumper && !lastRightBumper) {
                intaking = !intaking;
                gamepad1.rumble(200);
            }
            lastRightBumper = gamepad1.right_bumper;

            // Launcher spin-up: press left trigger to toggle
            boolean leftTrigger = gamepad1.left_trigger > 0.5;
            if (leftTrigger && !lastLeftTrigger) {
                launching = !launching;
                gamepad1.rumble(200);
                gateOpen = false;                // start AND stop of a launch: gate holds the balls
                gateOpenedThisLaunch = false;
                atSpeedLoops = 0;
            }
            lastLeftTrigger = leftTrigger;

            double launcherRpm = Math.abs(launcherMotor.getVelocity()) * 60.0 / LAUNCHER_TICKS_PER_REV;
            boolean launcherAtSpeed = Math.abs(launcherRpm - LAUNCHER_TARGET_RPM) < LAUNCHER_TOLERANCE_RPM;

            // Gate, manual: tap Y to flip it open/closed (any time)
            if (gamepad1.y && !lastY) gateOpen = !gateOpen;
            lastY = gamepad1.y;

            // Gate, launch sequence: open once the launcher has been at speed for a few loops.
            // It then STAYS open for the rest of the launch (the boost refills the speed between
            // balls), and closes again when the launch is turned off.
            atSpeedLoops = (launching && launcherAtSpeed) ? atSpeedLoops + 1 : 0;
            if (launching && !gateOpenedThisLaunch && atSpeedLoops >= GATE_AT_SPEED_LOOPS) {
                gateOpen = true;
                gateOpenedThisLaunch = true;
                gamepad1.rumble(100);
            }
            // Gate tuning: dpad up/down nudges the position the gate is at right now
            // (tap = one step, hold = keeps stepping; works on either gamepad)
            boolean dpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
            boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;
            double nudge = 0;
            boolean newPress = (dpadUp && !lastDpadUp) || (dpadDown && !lastDpadDown);
            if (newPress || ((dpadUp || dpadDown) && gateRepeatTimer.seconds() > GATE_REPEAT_SEC)) {
                nudge = dpadUp ? GATE_STEP : -GATE_STEP;
                gateRepeatTimer.reset();
                gateTaps++;
                gamepad1.rumble(50);
            }
            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;
            if (gateOpen) gateOpenPos = Range.clip(gateOpenPos + nudge, 0, 1);
            else gateHoldPos = Range.clip(gateHoldPos + nudge, 0, 1);
            if (gate != null) gate.setPosition(gateOpen ? gateOpenPos : gateHoldPos);

            // Work out what each motor should do, then set each one only once per loop
            // (setting a motor twice in one loop makes it stutter)
            boolean launcherOn = false;
            double intakePower = 0;
            double feederPower = 0;
            boolean feederSlow = false; // true = run feeder at FEEDER_INTAKE_RPM

            if (launching) {
                launcherOn = true;
                intakePower = SPINUP_INTAKE_POWER;
                if (gateOpen || gate == null) {
                    feederPower = SPINUP_FEEDER_POWER;  // gate open: push the balls up to the launcher
                } else {
                    feederSlow = true;                  // gate closed: just stage the balls against it
                }
            } else if (intaking) {
                intakePower = INTAKE_SPEED;
                feederSlow = true;
            }

            // Test buttons (hold): run one motor on its own, overrides the above
            if (gamepad1.a) {
                launcherOn = true; // A = launcher only
            }
            if (gamepad1.b) {
                feederPower = SPINUP_FEEDER_POWER; // B = feeder only
                feederSlow = false;
            }
            if (gamepad1.x) {
                intakePower = INTAKE_SPEED;        // X = intake only
            }

            // Eject (hold left bumper): run intake + feeder backwards to spit out pollen.
            // Overrides everything else for those two motors.
            boolean ejecting = gamepad1.left_bumper;
            if (ejecting) {
                intakePower = -EJECT_POWER;
                feederSlow = false;
            }

            boolean boosting = launcherOn && launcherRpm < LAUNCHER_TARGET_RPM - BOOST_BELOW_RPM;
            if (!launcherOn) {
                launcherMotor.setVelocity(0);
            } else if (boosting) {
                launcherMotor.setPower(1.0); // full power to recover speed fast after a ball
            } else {
                launcherMotor.setVelocity(LAUNCHER_TARGET_RPM * LAUNCHER_TICKS_PER_REV / 60.0); // PIDF hold
            }
            intakeMotor.setVelocity(intakePower * INTAKE_TICKS_PER_SEC); // intakePower 1.0 = INTAKE_RPM
            if (ejecting) {
                feederMotor.setVelocity(-EJECT_POWER * INTAKE_TICKS_PER_SEC); // same speed as intake, reversed
            } else if (feederSlow) {
                feederMotor.setVelocity(FEEDER_INTAKE_TICKS_PER_SEC); // slow staging speed
            } else {
                feederMotor.setPower(feederPower);
            }

            telemetry.addData("Test: launcher (A) / feeder (B) / intake (X)",
                    (gamepad1.a ? "LAUNCHER " : "") + (gamepad1.b ? "FEEDER " : "") + (gamepad1.x ? "INTAKE" : ""));
            telemetry.addData("Ejecting (LB)", ejecting);
            telemetry.addData("Intake RPM", "%.0f / %.0f", Math.abs(intakeMotor.getVelocity()) * 60.0 / INTAKE_TICKS_PER_REV, INTAKE_RPM);
            telemetry.addData("Intaking", intaking);
            telemetry.addData("Launcher", launching ? (launcherAtSpeed ? "AT SPEED" : "SPINNING UP") : "OFF");
            telemetry.addData("Gate (Y)", gate == null ? "not configured"
                    : String.format("%s  (pos %.3f)", gateOpen ? "OPEN - balls go up" : "HOLDING",
                    gateOpen ? gateOpenPos : gateHoldPos));
            telemetry.addData("Gate tune (dpad up/down)", "HOLD %.3f   OPEN %.3f  <- copy into the code  (steps: %d)",
                    gateHoldPos, gateOpenPos, gateTaps);
            telemetry.addData("Launcher RPM", "%.0f / %.0f%s", launcherRpm, LAUNCHER_TARGET_RPM, boosting ? "  BOOST" : "");
            telemetry.addData("Feeder RPM", feederMotor.getVelocity() * 60.0 / FEEDER_TICKS_PER_REV);
            telemetry.addData("Turret power", turretPower);
            telemetry.addData("Turret lock", turretEncoder == null ? "stop only (no encoder)"
                    : turretHoldBroken ? "HOLD OFF: flip TURRET_HOLD_DIRECTION"
                    : String.format("holding %.1f deg (now %.1f)", turretHoldAngle, turretAngle));
            telemetry.addData("Drive (y)", y);
            telemetry.addData("Strafe (x)", x);
            telemetry.addData("Turn (rz)", rz);
            telemetry.update();
        }
    }
}
