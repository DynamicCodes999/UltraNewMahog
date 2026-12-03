package org.firstinspires.ftc.teamcode.pedro.teleop;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

import java.util.Locale;

/**
 * Competition TeleOp. One driver can do everything on gamepad 1. The turret aims at our hive by
 * itself, the launcher speed follows the distance, and one press of the left trigger shoots
 * everything.
 *
 *   Left stick        drive and strafe           Right stick X     turn
 *   Right trigger     hold for slow, precise driving (the harder you press, the slower)
 *   Left trigger      press to start shooting: only the launcher spins up (intake and feeder off,
 *                     gate closed), then the gate opens with everything on (it doesn't wait for
 *                     the turret) and it keeps shooting. Between balls it waits for the launcher
 *                     to get back up to speed. It doesn't stop on its own: press again to stop.
 *   Y                 gate open/closed by hand, for clearing a jam
 *   Right bumper      intake on/off (intake only, the feeder stays off)
 *   Left bumper       hold to spit the pollen back out (intake + feeder backwards)
 *   A                 keep the launcher spinning, so the next shot fires right away
 *   X                 turret auto-aim on/off (off = the turret stays locked where it is)
 *   Dpad left/right   turn the turret by hand. Auto-aim takes over again when you let go: it
 *                     locks on if it sees the tags, otherwise it waits a moment, then faces forward.
 *
 * No tags in view: the turret faces straight forward and stays locked there while you drive.
 *   Back (hold 1 s)   the turret is pointing straight forward now (re-zero it)
 *
 * Gamepad 2 is optional: a second person can use all the same buttons except driving.
 *
 * Gate timing: it opens once the launcher has been at speed for 0.5 s (drivetest waits 2 s),
 * and stays open until you press LT again.
 *
 * Before start: X blue, B red. After an auto, it starts on the auto's alliance and position.
 * Gamepad light: green ready to shoot, yellow sees our hive, red no tags.
 * Robot light ("light", goBILDA RGB, servo port): green launcher up to speed, teal camera locked
 * on the tags, off otherwise.
 * Rumbles: short when the turret locks on, long when a volley is done, two pulses at 1:00 left,
 * three at 0:20 left.
 */
@TeleOp(name = "drive")
public class drive extends LinearOpMode {

    // Drive
    static final double SLOW_MIN = 0.35;            // right trigger all the way = 35% speed
    // Heading hold: while you drive or strafe without turning, the Pinpoint keeps the robot
    // pointing the same way, so a straight strafe stays straight.
    static final boolean HEADING_HOLD = true;
    static final double HOLD_P = 0.02;              // turn power per degree off
    static final double HOLD_MAX = 0.3;             // most turn power it adds
    static final double HOLD_AFTER_TURN_SEC = 0.3;  // after you let go of turn, wait this long before locking
    // Sticks inside this count as centered, so the power is exactly 0 and the wheels brake.
    // A worn stick resting at 0.03 used to send a tiny power, and the wheels rolled instead of braking.
    static final double STICK_DEADZONE = 0.08;
    // Active brake: when you let go of the sticks, push the wheels against the motion the Pinpoint
    // measures until the robot stops. BRAKE mode alone only shorts the motors, and a heavy robot
    // at full speed slides a long way on that.
    static final boolean ACTIVE_BRAKE = true;
    static final double BRAKE_P = 0.025;               // power per inch/s of sliding
    static final double BRAKE_TURN_P = 0.005;          // turn power per deg/s of spinning
    static final double BRAKE_MAX = 0.5;               // most power the brake uses
    static final double BRAKE_STOP_SPEED = 3;          // in/s: slower than this counts as stopped
    static final double BRAKE_STOP_SPIN = 15;          // deg/s
    static final double BRAKE_MAX_SEC = 1.0;           // only right after letting go, so it doesn't fight pushes later
    static final double BRAKE_RUNAWAY = 8;             // in/s faster than at let-go means it's pushing the wrong way: stop braking

    // Intake
    static final double RB_FEEDER_RPM = 100;           // feeder speed while RB has the intake on

    // Turret
    static final double MANUAL_TURRET_POWER = 0.5;
    static final double REZERO_HOLD_SEC = 1.0;

    // Launcher speed from distance
    static final double BALL_FLIGHT_SEC = 0.35;      // corrects the distance while driving toward or away
    static final double NO_DISTANCE_RPM = 2450;      // when the distance is unknown (drivetest's speed)
    static final double HOLD_DISTANCE_SEC = 2.0;     // keep the last camera distance this long

    // Gate timing
    static final int GATE_AT_SPEED_LOOPS = 3;        // launcher at speed this many loops in a row
    static final double GATE_EXTRA_WAIT_SEC = 0.5;   // ...then this much longer before the gate opens (was 2.0)
    static final double BALL_DIP_RPM = 150;          // launcher this far below target = a ball went out

    // Match clock
    static final double TELEOP_SEC = 120;

    private enum Shot { IDLE, WAITING, FIRING }

    private static String turretWord(Turret.State s) {
        switch (s) {
            case LOCKED: return "locked on";
            case COAST: return "lost the tags, coasting";
            case ODOMETRY: return "no tags, aiming at the hive from odometry";
            case HOLD: return "no tags, holding toward the hive";
            case FORWARD: return "no tags, locked facing forward";
            case SEARCH: return "searching";
            case MANUAL: return "moved by hand";
            default: return "auto-aim off, held still";
        }
    }

    @Override
    public void runOpMode() {
        DcMotor leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // an auto can leave them in another mode
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        Alliance alliance = PoseStorage.alliance != null ? PoseStorage.alliance : Alliance.RED;
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags, if the tilt is set up
        RobotMotion motion = new RobotMotion(hardwareMap);
        Turret turret = new Turret(hardwareMap, "axon");
        turret.setForwardWhenLost(true);   // no tags: face forward and lock there
        IndicatorLight light = new IndicatorLight(hardwareMap, "light");   // goBILDA RGB light
        Shooter shooter = new Shooter(hardwareMap);
        Plow plow = new Plow(hardwareMap, false);   // folds up at start, not in INIT
        shooter.setDirectGate(true);                           // drive times the gate itself (drivetest's timing)
        ShotTable table = new ShotTable();

        // After an auto: start where it ended (used once).
        boolean fromAuto = PoseStorage.isFresh();
        if (fromAuto) {
            turret.startFrom(PoseStorage.turretAngleDeg);   // the turret isn't forward after an auto
            motion.setPose(PoseStorage.lastPose);
            PoseStorage.consume();
        }

        while (opModeInInit()) {
            if (gamepad1.xWasPressed() | gamepad2.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed() | gamepad2.bWasPressed()) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            motion.update();

            telemetry.addLine(fromAuto ? "Starting where the auto ended. Don't move the turret by hand."
                    : "Point the turret straight forward, then press start.");
            telemetry.addData("Alliance", alliance + ". X blue, B red");
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED"
                    : tracker.hasTarget() ? "sees our hive" : "no tags in view");
            if (!shooter.hasGate()) telemetry.addLine("No \"gate\" servo in the config, so the gate is off.");
            if (!light.isConnected()) telemetry.addLine("No \"light\" servo in the config, so the light is off.");
            telemetry.addData("Turret", Turret.isServoSetUp()
                    ? String.format(Locale.US, "set up: forward %.3f, stops %.3f left / %.3f right",
                            Turret.SERVO_FORWARD_POS, Turret.LEFT_LIMIT_POS, Turret.RIGHT_LIMIT_POS)
                    : "NOT SET UP, it won't move. Run TurretServoTune.");
            telemetry.addLine();
            telemetry.addLine("LT shoot all, no aim wait (again to cancel).");
            telemetry.addLine("RB intake on/off. Hold LB spit out. Hold RT slow.");
            telemetry.addLine("A keep launcher spinning. X auto-aim on/off.");
            telemetry.addLine("Dpad L/R turret by hand. Y gate open/closed.");
            telemetry.addLine("Dpad down plow down/up.");
            telemetry.addLine("Gamepad 2 can use the same buttons, except driving.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        plow.up();   // start with the plow folded up
        PoseStorage.alliance = alliance;   // the next OpMode starts on this alliance too
        // Clear any presses from INIT, so none of them count as a button press now.
        for (Gamepad g : new Gamepad[]{gamepad1, gamepad2}) {
            g.xWasPressed(); g.aWasPressed(); g.yWasPressed(); g.bWasPressed();
            g.rightBumperWasPressed(); g.dpadUpWasPressed(); g.dpadDownWasPressed();
        }

        FieldMap map = new FieldMap(alliance);
        if (motion.hasOdometry() && fromAuto) {
            double[] hive = map.hiveCenter();
            turret.setHiveFieldPosition(hive[0], hive[1]);   // aim from odometry until the camera sees tags
        }

        ElapsedTime matchTimer = new ElapsedTime();
        boolean rumbled60 = false, rumbled20 = false;

        boolean tracking = true;
        boolean intakeOn = false;
        boolean keepSpinning = false;
        boolean gateHeld = false;
        boolean wasLocked = false;
        boolean lastLT = false;
        ElapsedTime backHeld = new ElapsedTime();
        boolean backWasDown = false, rezeroed = false;

        double distance = Double.NaN;
        String distanceSource = "none";
        ElapsedTime sinceCameraDistance = new ElapsedTime();

        Shot shot = Shot.IDLE;
        boolean forced = false;
        int atSpeedLoops = 0;
        ElapsedTime atSpeedTimer = new ElapsedTime();
        ElapsedTime openTimer = new ElapsedTime();
        ElapsedTime lastBallTimer = new ElapsedTime();
        boolean wasDip = false;
        int ballsOut = 0;
        String lastVolley = "";
        ElapsedTime sinceTurn = new ElapsedTime();
        double holdDeg = motion.getHeadingDeg();
        boolean holding = false;
        ElapsedTime brakeTimer = new ElapsedTime();
        boolean braking = false, brakeOff = false;
        double brakeStartSpeed = 0, brakeStartSpin = 0;
        String brakeNote = "";

        while (opModeIsActive()) {
            // Buttons: gamepad 1, or gamepad 2 for everything except driving.
            // Each "was pressed" is read once per loop per gamepad.
            boolean xPressed = gamepad1.xWasPressed() | gamepad2.xWasPressed();
            boolean aPressed = gamepad1.aWasPressed() | gamepad2.aWasPressed();
            boolean yPressed = gamepad1.yWasPressed() | gamepad2.yWasPressed();
            boolean rbPressed = gamepad1.rightBumperWasPressed() | gamepad2.rightBumperWasPressed();
            if (gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed()) plow.toggle();
            boolean lt = gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5;
            boolean ltPressed = lt && !lastLT;
            lastLT = lt;
            boolean ejecting = gamepad1.left_bumper || gamepad2.left_bumper;
            boolean back = gamepad1.back || gamepad2.back;
            boolean dpadLeft = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean dpadRight = gamepad1.dpad_right || gamepad2.dpad_right;

            // ---------------- Drive ----------------
            double slow = 1.0 - (1.0 - SLOW_MIN) * gamepad1.right_trigger;
            double sx = deadzone(gamepad1.left_stick_x);
            double sy = deadzone(gamepad1.left_stick_y);
            double sr = deadzone(gamepad1.right_stick_x);
            double x = Math.pow(sx, 3) * slow;
            double y = -Math.pow(sy, 3) * slow;
            double turn = Math.pow(sr, 3) * slow;

            boolean turning = sr != 0;
            boolean moving = sx != 0 || sy != 0;
            if (turning) sinceTurn.reset();
            if (!HEADING_HOLD || !motion.hasOdometry() || turning || !moving
                    || sinceTurn.seconds() < HOLD_AFTER_TURN_SEC) {
                holdDeg = motion.getHeadingDeg();   // lock to wherever we point when the hold starts
                holding = false;
            } else {
                holding = true;
                double off = motion.getHeadingDeg() - holdDeg;   // + = drifted left (counter-clockwise)
                if (Math.abs(off) > 45) {   // heading jumped (re-zero, big hit): lock to the new heading
                    holdDeg = motion.getHeadingDeg();
                    off = 0;
                }
                turn = Math.max(-HOLD_MAX, Math.min(HOLD_MAX, HOLD_P * off));   // + turn = turn right
            }

            // Active brake (see ACTIVE_BRAKE). Robot-relative speeds from the Pinpoint.
            boolean sticksIdle = !moving && !turning;
            double vF = motion.getRobotVxForward(), vL = motion.getRobotVyLeft();
            double speed = Math.hypot(vF, vL), spin = motion.getYawRateDegPerSec();
            if (!sticksIdle) {
                braking = false;
                brakeOff = false;
                brakeNote = "";
            } else if (ACTIVE_BRAKE && motion.hasOdometry() && !brakeOff) {
                if (!braking) { braking = true; brakeTimer.reset(); brakeStartSpeed = speed; brakeStartSpin = Math.abs(spin); }
                if (speed > brakeStartSpeed + BRAKE_RUNAWAY || Math.abs(spin) > brakeStartSpin + 60) {
                    brakeOff = true;   // safety: getting faster, so the brake is pushing the wrong way
                    brakeNote = "active brake turned itself off (sped up instead of slowing)";
                } else if (brakeTimer.seconds() < BRAKE_MAX_SEC) {
                    if (speed > BRAKE_STOP_SPEED) {
                        y = clip(-BRAKE_P * vF, BRAKE_MAX);   // moving forward: push back
                        x = clip(BRAKE_P * vL, BRAKE_MAX);    // sliding left: push right (+x strafes right)
                    }
                    if (Math.abs(spin) > BRAKE_STOP_SPIN) turn = clip(BRAKE_TURN_P * spin, BRAKE_MAX);   // spinning left: turn right
                }
            }

            // Scale down together so a full strafe plus a correction keeps its direction.
            double scale = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(turn));
            leftFront.setPower((y + x + turn) / scale);
            leftBack.setPower((y - x + turn) / scale);
            rightFront.setPower((y - x - turn) / scale);
            rightBack.setPower((y + x - turn) / scale);

            // ---------------- Turret ----------------
            if (xPressed) {
                tracking = !tracking;
                rumbleBoth(150);
            }
            turret.setTrackingEnabled(tracking);
            double manual = 0;
            if (dpadLeft) manual = -MANUAL_TURRET_POWER;
            else if (dpadRight) manual = MANUAL_TURRET_POWER;

            // Back held 1 s: the turret is pointing forward now
            if (back && !backWasDown) { backHeld.reset(); rezeroed = false; }
            if (back && !rezeroed && backHeld.seconds() >= REZERO_HOLD_SEC) {
                turret.rezero();
                rezeroed = true;
                rumbleBoth(400);
            }
            backWasDown = back;

            motion.update();
            tracker.update();
            turret.update(tracker, motion, manual);

            boolean locked = turret.getState() == Turret.State.LOCKED;
            // With auto-aim off or no camera, the driver aims, so don't wait for the aim.
            boolean aimNeeded = tracking && tracker.isConnected();
            boolean aimOk = !aimNeeded || (tracker.isShotAllowed() && turret.isSteadyOnTarget());

            // ---------------- Distance and launcher speed ----------------
            double camRange = tracker.getTargetRangeIn();
            double odoRange = turret.getOdometryDistance(motion);
            if (!Double.isNaN(camRange)) {
                distance = Double.isNaN(distance) || !distanceSource.equals("camera")
                        ? camRange : 0.7 * distance + 0.3 * camRange;
                distanceSource = "camera";
                sinceCameraDistance.reset();
            } else if (!Double.isNaN(odoRange)) {
                distance = odoRange;
                distanceSource = "odometry";
            } else if (!Double.isNaN(distance) && sinceCameraDistance.seconds() < HOLD_DISTANCE_SEC) {
                distanceSource = "last seen";
            } else {
                distance = Double.NaN;
                distanceSource = "none";
            }
            double shotDistance = Double.isNaN(distance) ? Double.NaN
                    : Math.max(12, distance - turret.getSpeedTowardTarget(motion) * BALL_FLIGHT_SEC);
            double targetRpm = Double.isNaN(shotDistance) ? NO_DISTANCE_RPM : table.rpmFor(shotDistance);
            shooter.setTargetRpm(targetRpm);

            // ---------------- Intake, launcher, gate button ----------------
            if (rbPressed) {
                intakeOn = !intakeOn;
                rumbleBoth(150);
            }
            if (aPressed) {
                keepSpinning = !keepSpinning;
                rumbleBoth(150);
            }
            if (yPressed) {
                gateHeld = !gateHeld;
                rumbleBoth(150);
            }

            // ---------------- One-press volley (drivetest's timing) ----------------
            if (ltPressed && shot != Shot.IDLE) {
                lastVolley = shot == Shot.FIRING ? ballsOut + " out" : "stopped before the gate opened";
                shot = Shot.IDLE;                       // pressed again: stop
                rumbleBoth(300);
            } else if (ltPressed) {
                shot = Shot.WAITING;
                forced = true;                          // shoot without waiting for the turret
                rumbleBoth(150);
            }
            boolean spinning = keepSpinning || shot != Shot.IDLE;

            // At speed GATE_AT_SPEED_LOOPS loops in a row, then GATE_EXTRA_WAIT_SEC more
            atSpeedLoops = (spinning && shooter.isAtSpeed()) ? atSpeedLoops + 1 : 0;
            if (atSpeedLoops == 1) atSpeedTimer.reset();
            boolean warmedUp = atSpeedLoops >= GATE_AT_SPEED_LOOPS && atSpeedTimer.seconds() >= GATE_EXTRA_WAIT_SEC;

            if (shot == Shot.WAITING && warmedUp && (forced || aimOk)) {
                shot = Shot.FIRING;                     // open the gate
                openTimer.reset();
                lastBallTimer.reset();
                wasDip = false;
                ballsOut = 0;
                rumbleBoth(100);
            } else if (shot == Shot.FIRING) {
                // Each ball makes the launcher dip: count them. It keeps going until LT again.
                boolean dip = shooter.getLauncherRpm() < targetRpm - BALL_DIP_RPM;
                if (dip && !wasDip) { ballsOut++; lastBallTimer.reset(); }
                wasDip = dip;
            }

            shooter.setSpinning(keepSpinning || shot != Shot.IDLE);
            shooter.setFeeding(shot == Shot.FIRING);
            // Spinning up, gate closed: only the launcher runs (intake and feeder off).
            // Gate open: feeder and intake both full (setFeeding). RB: intake, and the feeder slow (RB_FEEDER_RPM).
            shooter.setStaging(false);
            shooter.setIntaking(intakeOn && shot == Shot.IDLE);
            shooter.setStageFeeder(true);
            shooter.setStageFeederRpm(RB_FEEDER_RPM);
            shooter.setEjecting(ejecting);
            shooter.setGateHeldOpen(gateHeld);
            shooter.update();

            // ---------------- Feedback: rumble and light ----------------
            if (locked && !wasLocked) rumbleBoth(150);
            wasLocked = locked;

            double left = TELEOP_SEC - matchTimer.seconds();
            if (!rumbled60 && left <= 60) { rumbled60 = true; gamepad1.rumbleBlips(2); gamepad2.rumbleBlips(2); }
            if (!rumbled20 && left <= 20) { rumbled20 = true; gamepad1.rumbleBlips(3); gamepad2.rumbleBlips(3); }

            int r, g, b;
            if (aimNeeded && aimOk) { r = 0; g = 255; b = 0; }
            else if (tracker.hasTarget()) { r = 255; g = 200; b = 0; }
            else { r = 255; g = 0; b = 0; }
            gamepad1.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
            // Robot light: green = launcher up to speed, teal = camera locked on the tags, off otherwise.
            if (shooter.isAtSpeed()) light.set(IndicatorLight.GREEN);
            else if (locked) light.set(IndicatorLight.TEAL);
            else light.off();
            gamepad2.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);

            // ---------------- Telemetry ----------------
            String why = aimNeeded ? tracker.shotBlockReason() : null;
            if (why == null && aimNeeded && !turret.isSteadyOnTarget()) why = "turret not on target yet";
            String status;
            if (ejecting) status = "Spitting pollen out";
            else if (shot == Shot.FIRING) status = "SHOOTING, " + ballsOut + " out so far. LT to stop.";
            else if (shot == Shot.WAITING) {
                if (!warmedUp) status = atSpeedLoops >= GATE_AT_SPEED_LOOPS
                        ? String.format(Locale.US, "At speed, gate opens in %.1f s", Math.max(0, GATE_EXTRA_WAIT_SEC - atSpeedTimer.seconds()))
                        : "Spinning up the launcher";
                else status = "Waiting to shoot: " + why;
            } else if (aimNeeded && aimOk) status = "Ready to shoot";
            else status = "Driving";
            telemetry.addLine(status);
            if (turret.safetyStop() != null) telemetry.addLine("TURRET STOPPED: " + turret.safetyStop());
            if (turret.atRangeLimit()) telemetry.addLine("The hive is past the turret's range. Turn the robot.");
            telemetry.addLine();

            double ang = turret.getAngleDeg();
            telemetry.addData("Turret", "%s, %.0f deg %s", turretWord(turret.getState()),
                    Math.abs(ang), ang >= 0 ? "left" : "right");
            telemetry.addData("Plow", "%s (dpad down)", plow.describe());
            telemetry.addData("Hive", !tracker.isConnected() ? "camera not connected"
                    : tracker.hasTarget() ? String.format(Locale.US, "%s cell, %d tags, %s",
                            tracker.getTargetCell() == HiveTracker.Cell.AUDIENCE ? "audience" : "far",
                            tracker.getTargetTagCount(), why == null ? "OK to shoot" : why)
                    : "not in view");
            telemetry.addData("Launcher", "%s, %.0f of %.0f RPM", !shooter.isSpinning() ? "off"
                            : warmedUp ? "ready" : shooter.isAtSpeed() ? "at speed, settling" : "spinning up",
                    shooter.getLauncherRpm(), targetRpm);
            telemetry.addData("Distance", Double.isNaN(distance) ? "unknown"
                    : String.format(Locale.US, "%.0f in (%s)", distance, distanceSource));
            telemetry.addData("Wheels", "%.0f in/s, %.0f deg/s, %s", speed, spin,
                    !sticksIdle ? "driving" : brakeOff || !ACTIVE_BRAKE || !motion.hasOdometry() ? "power 0, brake mode"
                            : braking && brakeTimer.seconds() < BRAKE_MAX_SEC && (speed > BRAKE_STOP_SPEED || Math.abs(spin) > BRAKE_STOP_SPIN)
                            ? "active braking" : "stopped");
            if (!brakeNote.isEmpty()) telemetry.addLine(brakeNote);
            telemetry.addData("Heading hold", !HEADING_HOLD ? "off" : !motion.hasOdometry() ? "off, no Pinpoint"
                    : holding ? "holding straight" : "ready");
            telemetry.addData("Intake", ejecting ? "spitting out" : shooter.isFeeding() ? "feeding the launcher"
                    : intakeOn ? String.format(Locale.US, "on, feeder %.0f RPM", RB_FEEDER_RPM) : "off");
            telemetry.addData("Gate", shooter.isFeeding() ? "open, shooting" : gateHeld ? "held open (Y to close)" : "closed");
            if (keepSpinning) telemetry.addLine("Launcher kept spinning (A)");
            if (!lastVolley.isEmpty()) telemetry.addData("Last volley", lastVolley);
            telemetry.addData("Time left", "%d:%02d", (int) Math.max(0, left) / 60, (int) Math.max(0, left) % 60);
            telemetry.update();
        }

        turret.stop();
        shooter.stop();
        light.off();
    }

    private static double clip(double v, double max) { return Math.max(-max, Math.min(max, v)); }

    /** 0 inside the deadzone, then 0 to 1 over the rest of the stick, so small moves still work. */
    private static double deadzone(double v) {
        double a = Math.abs(v);
        if (a < STICK_DEADZONE) return 0;
        return Math.signum(v) * (a - STICK_DEADZONE) / (1 - STICK_DEADZONE);
    }

    private void rumbleBoth(int ms) {
        gamepad1.rumble(ms);
        gamepad2.rumble(ms);
    }
}
