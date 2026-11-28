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
 *   Left trigger       press ONCE to shoot: launcher spins up, gate opens 2 s after it's at
 *                      speed, stays open until no ball has gone out for 1 s (2 to 5 s in all),
 *                      then closes and everything stops. Press again to stop early.
 *   Y (tap)            gate open / closed (manual test)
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
    private static final double TURRET_HOLD_KP = 0.02;   // hold strength, power per degree (was 0.01, too weak)
    private static final double TURRET_HOLD_KS = 0.05;   // min power to move
    private static final double TURRET_HOLD_DEADBAND = 1.0; // degrees
    private static final double TURRET_HOLD_MAX = 0.9;
    // The hold only gives up if pushing for half a second makes it this much further off (pushing
    // the wrong way). Being knocked far off by turning is fine, it pushes back.
    private static final double TURRET_WRONG_WAY_DEG = 20;
    private final ElapsedTime holdCheckTimer = new ElapsedTime();
    private double holdCheckErr = 0;
    private static final double TURRET_HOLD_DIRECTION = 1.0; // flip to -1 if the hold pushes the wrong way
    private double turretAngle = 0, turretLastRaw = Double.NaN, turretHoldAngle = 0;
    private boolean turretHoldBroken = false;

    // Intake: goBILDA 1150 RPM motor ("intake"), reversed, speed-controlled (needs encoder cable)
    private DcMotorEx intakeMotor;
    private static final double INTAKE_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double INTAKE_RPM = 500;             // intake speed (was 350)
    private static final double INTAKE_TICKS_PER_SEC = INTAKE_RPM * INTAKE_TICKS_PER_REV / 60.0;
    private static final double INTAKE_SPEED = 1.0;           // 1.0 = run at INTAKE_RPM
    // Eject ("poop"): intake + feeder backwards at the same speed as the intake
    private static final double EJECT_POWER = 1.0;            // 1.0 = INTAKE_RPM in reverse
    private boolean intaking = false;
    private boolean lastRightBumper = false;

    // Feeder: goBILDA 1150 RPM motor ("feeder"). While intaking it runs gently so the first ball
    // rides up and sits under the gate, then it stops so it never shoves the ball into the gate.
    // (It used to run on speed control: with a ball stuck at the gate, speed control keeps adding
    // power up to full, and that pushed the gate servo backwards to a third spot.)
    private DcMotorEx feederMotor;
    private static final double FEEDER_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double FEEDER_STAGE_POWER = 0.3;     // gentle push while staging (fixed power, not speed control)
    private static final double FEEDER_STALL_RPM = 60;        // slower than this = the ball is at the gate
    private static final double FEEDER_STALL_SEC = 0.15;      // ...for this long, then the feeder stops
    private final ElapsedTime feederRunTimer = new ElapsedTime();
    private final ElapsedTime feederSlowTimer = new ElapsedTime();
    private boolean feederWasStaging = false;
    private boolean ballAtGate = false;                       // staged: feeder stays off until the gate opens
    // The gate needs a moment to move, so the feeder never pushes a ball while it's moving.
    private static final double GATE_MOVE_SEC = 0.25;

    // Launcher ("launcher"): goBILDA 6000 RPM motor (5203 1:1, 28 ticks/rev), velocity control.
    // Left trigger toggles the launch sequence: launcher, feeder and intake all start
    // together while the gate is closed; the gate opens once the launcher is at speed.
    private DcMotorEx launcherMotor;
    private static final double LAUNCHER_TICKS_PER_REV = 28;  // goBILDA 6000 RPM
    private static final double LAUNCHER_TARGET_RPM = 2450;
    private static final double LAUNCHER_TOLERANCE_RPM = 150; // "at speed" window
    // PIDF for the launcher velocity loop. F = 32767 / max ticks/sec (6000 RPM = 2800 t/s) ~= 11.7
    // P was 10: too weak, launcher recovered slowly after each ball. Raise if still slow,
    // lower if the RPM oscillates/overshoots.
    private static final double LAUNCHER_P = 14.0; // 65.0 : 11/27/26
    private static final double LAUNCHER_I = 0.0;
    private static final double LAUNCHER_D = 0.0;
    private static final double LAUNCHER_F = 11.7; // 11.7 : 11/27/26
    private static final double SPINUP_FEEDER_POWER = 1.0;
    private static final double SPINUP_INTAKE_POWER = 1.0; // 1.0 = INTAKE_RPM
    // Fast recovery: whenever the launcher is this far below target, give it full power
    // instead of waiting on the PIDF, so it gets back to speed between balls quicker.
    private static final double BOOST_BELOW_RPM = 100;
    private boolean launching = false;
    private boolean lastLeftTrigger = false;

    // Gate ("gate" in the hub config): regular position servo, a small stick that blocks
    // the balls from going up into the launcher/turret. It only ever goes to these two spots.
    private Servo gate;                                        // null if not in the config
    private static final double GATE_CLOSED_POS = 0.2;      //  0.3
    private static final double GATE_OPEN_POS = 0.1;         // 0.09
    private static final int GATE_AT_SPEED_LOOPS = 3;          // launcher must be at speed this many loops in a row
    private static final double GATE_EXTRA_WAIT_SEC = 2.0;     // ...then this much longer before the gate opens (was 1.0)
    private static final double GATE_CLOSE_DELAY_SEC = 1.0;    // close once no ball has gone out for this long
    private static final double GATE_MIN_OPEN_SEC = 2.0;       // always stay open at least this long
    private static final double GATE_MAX_OPEN_SEC = 5.0;       // never stay open longer than this
    private static final double BALL_DIP_RPM = 150;
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private final ElapsedTime openTimer = new ElapsedTime();
    private final ElapsedTime lastBallTimer = new ElapsedTime();
    private boolean wasDip = false;
    private int ballsOut = 0;
    private boolean finishing = false;                         // volley over: feeder off, gate closes, then stop
    private final ElapsedTime finishTimer = new ElapsedTime();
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
            gate.setPosition(GATE_CLOSED_POS);                    // start closed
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

        telemetry.addLine("Drive test is ready.");
        if (gate == null) telemetry.addLine("No \"gate\" servo in the config, so the gate is off.");
        if (turretEncoder == null) telemetry.addLine("No \"turretEncoder\" in the config, so the turret can't hold its angle.");
        telemetry.addLine();
        telemetry.addLine("Left stick drives, right stick turns.");
        telemetry.addLine("Left trigger once: shoot (stops by itself). Right bumper: intake on/off.");
        telemetry.addLine("Hold left bumper to spit balls out.");
        telemetry.addLine("Dpad left/right: nudge the turret.");
        telemetry.addLine("Y: open/close the gate.");
        telemetry.addLine("Hold A, B or X to run only the launcher, feeder or intake.");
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
                holdCheckTimer.reset();
                holdCheckErr = 0;
            } else if (turretEncoder != null && !turretHoldBroken) {
                // Locked: push back toward the hold angle if driving knocks it
                double err = turretHoldAngle - turretAngle;
                if (Math.abs(err) <= TURRET_HOLD_DEADBAND) {
                    turretPower = 0;
                    holdCheckTimer.reset();
                    holdCheckErr = Math.abs(err);
                } else {
                    turretPower = TURRET_HOLD_DIRECTION * Range.clip(
                            TURRET_HOLD_KP * err + TURRET_HOLD_KS * Math.signum(err),
                            -TURRET_HOLD_MAX, TURRET_HOLD_MAX);
                    if (holdCheckTimer.seconds() > 0.5) {
                        if (Math.abs(err) > holdCheckErr + TURRET_WRONG_WAY_DEG) {
                            turretHoldBroken = true;            // pushing made it worse: wrong direction
                            turretPower = 0;
                        }
                        holdCheckTimer.reset();
                        holdCheckErr = Math.abs(err);
                    }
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

            // Launch: press left trigger ONCE. It spins up, opens the gate 2 s after reaching speed,
            // shoots until no ball has gone out for 1 s, then closes the gate and stops by itself.
            // Pressing it again in the middle stops right away.
            boolean leftTrigger = gamepad1.left_trigger > 0.5;
            if (leftTrigger && !lastLeftTrigger) {
                gamepad1.rumble(200);
                if (launching && gateOpen && !finishing) {
                    finishing = true;            // stop early, but still feeder first, then the gate
                    finishTimer.reset();
                } else if (!launching) {
                    launching = true;
                    finishing = false;
                    gateOpen = false;
                    gateOpenedThisLaunch = false;
                    atSpeedLoops = 0;
                } else if (!gateOpen) {
                    launching = false;           // stopped before the gate opened
                }
            }
            lastLeftTrigger = leftTrigger;

            double launcherRpm = Math.abs(launcherMotor.getVelocity()) * 60.0 / LAUNCHER_TICKS_PER_REV;
            boolean launcherAtSpeed = Math.abs(launcherRpm - LAUNCHER_TARGET_RPM) < LAUNCHER_TOLERANCE_RPM;

            // Gate, manual: tap Y to flip it open/closed (any time)
            if (gamepad1.y && !lastY) gateOpen = !gateOpen;
            lastY = gamepad1.y;

            // Open once the launcher has been at speed for GATE_EXTRA_WAIT_SEC.
            atSpeedLoops = (launching && launcherAtSpeed) ? atSpeedLoops + 1 : 0;
            if (atSpeedLoops == 1) atSpeedTimer.reset();             // just got to speed
            if (launching && !gateOpenedThisLaunch && atSpeedLoops >= GATE_AT_SPEED_LOOPS
                    && atSpeedTimer.seconds() >= GATE_EXTRA_WAIT_SEC) {
                gateOpen = true;
                gateOpenedThisLaunch = true;
                openTimer.reset();
                lastBallTimer.reset();
                ballsOut = 0;
                wasDip = false;
                gamepad1.rumble(100);
            }
            // While open: each ball makes the launcher dip. Close once none has gone out for a while.
            if (launching && gateOpenedThisLaunch) {
                boolean dip = launcherRpm < LAUNCHER_TARGET_RPM - BALL_DIP_RPM;
                if (dip && !wasDip) { ballsOut++; lastBallTimer.reset(); }
                wasDip = dip;
                boolean noMoreBalls = openTimer.seconds() >= GATE_MIN_OPEN_SEC
                        && lastBallTimer.seconds() >= GATE_CLOSE_DELAY_SEC;
                if (!finishing && (noMoreBalls || openTimer.seconds() >= GATE_MAX_OPEN_SEC)) {
                    finishing = true;            // feeder stops first, gate closes a moment later
                    finishTimer.reset();
                }
            }
            if (finishing && finishTimer.seconds() >= GATE_MOVE_SEC) {
                gateOpen = false;                // feeder has stopped, nothing is pushing on the gate
            }
            if (finishing && finishTimer.seconds() >= 2 * GATE_MOVE_SEC) {
                finishing = false;               // gate is closed: everything stops
                launching = false;
                gateOpenedThisLaunch = false;
                atSpeedLoops = 0;
                gamepad1.rumble(300);
            }
            if (gate != null) gate.setPosition(gateOpen ? GATE_OPEN_POS : GATE_CLOSED_POS);

            // Work out what each motor should do, then set each one only once per loop
            // (setting a motor twice in one loop makes it stutter)
            boolean launcherOn = false;
            double intakePower = 0;
            double feederPower = 0;
            boolean feederSlow = false; // true = gentle staging push (stops once the ball is at the gate)

            if (launching) {
                launcherOn = true;
                boolean gateFullyOpen = gateOpenedThisLaunch && openTimer.seconds() >= GATE_MOVE_SEC;
                if (gate == null || (gateFullyOpen && !finishing)) {
                    intakePower = SPINUP_INTAKE_POWER;
                    feederPower = SPINUP_FEEDER_POWER;  // gate open: push the balls up to the launcher
                } else if (!finishing) {
                    intakePower = SPINUP_INTAKE_POWER;  // spinning up: keep the balls in
                    feederSlow = true;                  // gate closed: stage gently, never shove the gate
                }                                       // finishing: feeder and intake off, gate closes
            } else if (intaking) {
                intakePower = INTAKE_SPEED;
                feederSlow = true;
            }
            if (gateOpen) ballAtGate = false;           // the staged ball went up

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
                // Gentle fixed power. Once the ball is at the gate the feeder slows right down: stop it.
                if (!feederWasStaging) { feederRunTimer.reset(); feederSlowTimer.reset(); }
                double feederRpm = Math.abs(feederMotor.getVelocity()) * 60.0 / FEEDER_TICKS_PER_REV;
                if (feederRpm >= FEEDER_STALL_RPM) feederSlowTimer.reset();
                if (feederRunTimer.seconds() > 0.3 && feederSlowTimer.seconds() > FEEDER_STALL_SEC) ballAtGate = true;
                feederMotor.setPower(ballAtGate ? 0 : FEEDER_STAGE_POWER);
            } else {
                feederMotor.setPower(feederPower);
            }

            feederWasStaging = feederSlow && !ejecting;
            if (ejecting || !intaking && !launching) ballAtGate = false;   // try staging again next time

            String doing;
            if (ejecting) doing = "spitting balls out";
            else if (finishing) doing = "done shooting, closing the gate";
            else if (launching) doing = gateOpen ? "shooting, " + ballsOut + " out so far" : "spinning up the launcher";
            else if (intaking) doing = "intaking";
            else doing = "driving";
            String testing = (gamepad1.a ? "launcher " : "") + (gamepad1.b ? "feeder " : "") + (gamepad1.x ? "intake" : "");
            if (!testing.isEmpty()) doing += ", testing only the " + testing.trim().replace(" ", " and ");
            telemetry.addData("Status", doing);
            telemetry.addLine();

            telemetry.addData("Launcher", "%.0f of %.0f RPM%s", launcherRpm, LAUNCHER_TARGET_RPM,
                    !launcherOn ? ", off" : boosting ? ", full power to catch up" : launcherAtSpeed ? ", at speed" : "");
            telemetry.addData("Intake", "%.0f of %.0f RPM", Math.abs(intakeMotor.getVelocity()) * 60.0 / INTAKE_TICKS_PER_REV, INTAKE_RPM);
            telemetry.addData("Feeder", "%.0f RPM%s", feederMotor.getVelocity() * 60.0 / FEEDER_TICKS_PER_REV,
                    ballAtGate ? ", ball at the gate, feeder stopped" : "");
            telemetry.addLine();

            if (gate == null) {
                telemetry.addData("Gate", "not in the config");
            } else {
                String wait = "";
                if (launching && !gateOpen) {
                    wait = atSpeedLoops >= GATE_AT_SPEED_LOOPS
                            ? String.format(java.util.Locale.US, ", opens in %.1f s", Math.max(0, GATE_EXTRA_WAIT_SEC - atSpeedTimer.seconds()))
                            : ", opens 2 s after the launcher is at speed";
                }
                telemetry.addData("Gate", "%s (%.2f)%s", gateOpen ? "open, balls go up" : "closed",
                        gateOpen ? GATE_OPEN_POS : GATE_CLOSED_POS, wait);
            }
            telemetry.addLine();

            if (turretEncoder == null) {
                telemetry.addData("Turret", "no encoder, just stops between nudges");
            } else if (turretHoldBroken) {
                telemetry.addData("Turret", "hold turned off: it pushed the wrong way. Flip TURRET_HOLD_DIRECTION.");
            } else {
                telemetry.addData("Turret", "at %.1f deg, holding %.1f deg", turretAngle, turretHoldAngle);
            }
            telemetry.addData("Turret power", "%.2f", turretPower);
            telemetry.update();
        }
    }
}
