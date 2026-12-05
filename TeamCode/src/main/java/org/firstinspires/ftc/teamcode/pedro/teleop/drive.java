package org.firstinspires.ftc.teamcode.pedro.teleop;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;
import org.firstinspires.ftc.teamcode.pedro.auto.CycleAuto;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

import java.util.List;
import java.util.Locale;

/**
 * Competition TeleOp. One driver can do everything on gamepad 1. The turret aims at our hive by
 * itself, the launcher speed follows the distance, and one press of the left trigger shoots
 * everything.
 *
 *   Left stick        drive and strafe           Right stick X     turn
 *                     (90% top speed, wheels brake when you let go)
 *   Left trigger      press once to shoot, the same way CycleAuto shoots (it uses CycleAuto's
 *                     numbers): the launcher spins up while the intake and feeder slowly stack the
 *                     balls under the closed gate, the gate opens once the launcher has been at
 *                     speed 1.25 s and the turret is on the hive (or after 1 s of waiting for the
 *                     turret), then it stops by itself 1 s after the last ball, after 4 balls, or
 *                     after 4 s. Press LT again to stop early.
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
 * Gate timing is the Shooter's, same as the autos: after the volley it stays open 0.5 s more,
 * runs the feeder backwards a moment so it doesn't close on a ball, then closes.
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

    // Drive: plain mecanum, same as drivetest, with a 90% top speed. Wheels on BRAKE.
    static final double MAX_DRIVE_POWER = 0.9;      // driving and strafing (was 1.0)
    static final double MAX_TURN_POWER = 0.9;       // turning (was 1.0)
    // Intake
    static final double RB_FEEDER_RPM = 60;            // feeder speed while RB has the intake on (was 100)

    // Turret
    static final double MANUAL_TURRET_POWER = 0.5;
    static final double REZERO_HOLD_SEC = 1.0;

    // Launcher speed from distance
    static final double BALL_FLIGHT_SEC = 0.35;      // corrects the distance while driving toward or away
    static final double NO_DISTANCE_RPM = 2250;      // when the hive isn't seen (was 2450)
    static final double HOLD_DISTANCE_SEC = 2.0;     // keep the last camera distance this long

    // Gate timing
    // Shooting uses CycleAuto's numbers (CycleAuto.FIRST_GATE_WAIT_SEC, AIM_WAIT_SEC, SPIN_UP_MAX_SEC,
    // VOLLEY_DONE_SEC, NO_SHOT_SEC, VOLLEY_MAX_SEC, END_AT_FOUR_SHOTS), so change them there.

    // Match clock
    static final double TELEOP_SEC = 120;
    // Loop speed: the screen only updates this often. Sending ~20 lines every loop slowed the
    // loop down, so the "stop" from the sticks reached the wheels late.
    static final double TELEMETRY_MS = 100;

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

        Alliance alliance = PoseStorage.alliance != null ? PoseStorage.alliance : Alliance.RED;
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags, if the tilt is set up
        RobotMotion motion = new RobotMotion(hardwareMap);
        Turret turret = new Turret(hardwareMap, "axon");
        turret.setForwardWhenLost(true);   // no tags: face forward and lock there
        IndicatorLight light = new IndicatorLight(hardwareMap, "light");   // goBILDA RGB light
        Shooter shooter = new Shooter(hardwareMap);
        Plow plow = new Plow(hardwareMap, false);   // folds up at start, not in INIT
        shooter.setGateOpenWaitSec(CycleAuto.FIRST_GATE_WAIT_SEC);   // gate timing exactly like CycleAuto
        BallCounter counter = new BallCounter();               // counts the balls going out, like CycleAuto
        shooter.setPauseBetweenBalls(false);                   // feeder and intake keep going when the launcher dips
        shooter.setHoldFeedSpeed(true);                        // ...and hold their speed instead of sagging with it
        ShotTable table = new ShotTable();

        // Wheel motors: set up AFTER everything above. RobotMotion builds a Pedro Follower (for the
        // Pinpoint), and Pedro's drivetrain setup switches all four drive motors to FLOAT. When
        // this was done first, Pedro undid the BRAKE and the robot coasted when you let go.
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // an auto can leave them in another mode
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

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
            telemetry.addLine("LT shoot, same as CycleAuto, stops by itself (again to cancel).");
            telemetry.addLine("RB intake on/off. Hold LB spit out.");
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
        ElapsedTime shotTimer = new ElapsedTime();   // since LT (waiting) or since the gate opened (firing)
        int volleyStartShots = 0;
        String lastVolley = "";

        // Loop speed: read every motor encoder on each hub in one go per loop, instead of one
        // message to the hub for every single read (same as the autos).
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        ElapsedTime telemetryTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        double loopMs = 0;
        int lastLed = -1;   // gamepad light color sent last, so it's only sent when it changes

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            loopMs = 0.9 * loopMs + 0.1 * loopTimer.milliseconds();   // smoothed, so it's readable
            loopTimer.reset();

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
            double x = Math.pow(gamepad1.left_stick_x, 3) * MAX_DRIVE_POWER;    // strafe
            double y = -Math.pow(gamepad1.left_stick_y, 3) * MAX_DRIVE_POWER;   // forward / back
            double turn = Math.pow(gamepad1.right_stick_x, 3) * MAX_TURN_POWER; // turn
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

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

            // ---------------- One-press volley, same as CycleAuto ----------------
            int shotsOut = counter.shotsTotal() - volleyStartShots;
            if (ltPressed && shot != Shot.IDLE) {
                lastVolley = shot == Shot.FIRING ? shotsOut + " out, stopped with LT" : "stopped before the gate opened";
                shot = Shot.IDLE;                       // pressed again: stop
                rumbleBoth(300);
            } else if (ltPressed) {
                shot = Shot.WAITING;
                shotTimer.reset();
                rumbleBoth(150);
            }

            if (shot == Shot.WAITING) {
                // CycleAuto's AIM step: launcher at speed long enough, then the turret on the hive,
                // or fire anyway after AIM_WAIT_SEC. Never wait more than SPIN_UP_MAX_SEC for speed.
                boolean ready = shooter.isReadyToFeed();
                if (!ready && shotTimer.seconds() > CycleAuto.SPIN_UP_MAX_SEC) {
                    shooter.skipWarmUp();
                    ready = true;
                }
                boolean aimedOrWaited = !aimNeeded || aimOk || shotTimer.seconds() > CycleAuto.AIM_WAIT_SEC;
                if (ready && aimedOrWaited) {
                    shot = Shot.FIRING;                 // open the gate
                    volleyStartShots = counter.shotsTotal();
                    counter.resetShotTimer();
                    shotTimer.reset();
                    shotsOut = 0;
                    rumbleBoth(100);
                }
            } else if (shot == Shot.FIRING) {
                // CycleAuto's FIRE step: stop once the balls stop coming out.
                boolean done = (shotsOut > 0 && counter.secSinceShot() > CycleAuto.VOLLEY_DONE_SEC)
                        || (shotsOut == 0 && shotTimer.seconds() > CycleAuto.NO_SHOT_SEC)
                        || (CycleAuto.END_AT_FOUR_SHOTS && shotsOut >= BallCounter.CAPACITY)
                        || shotTimer.seconds() > CycleAuto.VOLLEY_MAX_SEC;
                if (done) {
                    lastVolley = shotsOut + " out";
                    shot = Shot.IDLE;                   // the Shooter closes the gate the same way as in the autos
                    counter.set(0);
                    rumbleBoth(300);
                }
            }

            shooter.setSpinning(keepSpinning || shot != Shot.IDLE);
            shooter.setFeeding(shot == Shot.FIRING);
            // Spinning up, gate closed: intake on and the feeder slowly stacks the balls under the gate,
            // like CycleAuto. Gate open: feeder and intake both full (setFeeding).
            // RB on its own: intake, and the feeder slow (RB_FEEDER_RPM).
            shooter.setStaging(false);
            shooter.setIntaking((intakeOn && shot == Shot.IDLE) || shot == Shot.WAITING);
            shooter.setStageFeeder(true);
            shooter.setStageFeederRpm(shot == Shot.WAITING ? Shooter.FEEDER_STAGE_RPM : RB_FEEDER_RPM);
            shooter.setEjecting(ejecting);
            shooter.setGateHeldOpen(gateHeld);
            shooter.update();
            counter.update(shooter);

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
            int led = (r << 16) | (g << 8) | b;
            if (led != lastLed) {   // only when it changes: each one is a message to the Driver Station
                lastLed = led;
                gamepad1.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
                gamepad2.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
            }
            // Robot light: green = launcher up to speed, teal = camera locked on the tags, off otherwise.
            if (shooter.isAtSpeed()) light.set(IndicatorLight.GREEN);
            else if (locked) light.set(IndicatorLight.TEAL);
            else light.off();

            // ---------------- Telemetry ----------------
            if (telemetryTimer.milliseconds() >= TELEMETRY_MS) {
                telemetryTimer.reset();
                String why = aimNeeded ? tracker.shotBlockReason() : null;
                if (why == null && aimNeeded && !turret.isSteadyOnTarget()) why = "turret not on target yet";
                String status;
                if (ejecting) status = "Spitting pollen out";
                else if (shot == Shot.FIRING) status = "SHOOTING, " + (counter.shotsTotal() - volleyStartShots) + " out so far. LT to stop.";
                else if (shot == Shot.WAITING) {
                    if (!shooter.isReadyToFeed()) status = shooter.isAtSpeed() ? "At speed, settling before the gate opens"
                            : "Spinning up the launcher";
                    else status = "Waiting for the turret: " + why;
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
                                : shooter.isReadyToFeed() ? "ready" : shooter.isAtSpeed() ? "at speed, settling" : "spinning up",
                        shooter.getLauncherRpm(), targetRpm);
                if (shooter.getUnjamCount() > 0) telemetry.addData("Jams cleared", shooter.getUnjamCount());
                telemetry.addData("Distance", Double.isNaN(distance) ? "unknown"
                        : String.format(Locale.US, "%.0f in (%s)", distance, distanceSource));
                telemetry.addData("Intake", ejecting ? "spitting out" : shooter.isFeeding() ? "feeding the launcher"
                        : intakeOn ? String.format(Locale.US, "on, feeder %.0f RPM", RB_FEEDER_RPM) : "off");
                telemetry.addData("Gate", shooter.isFeeding() ? "open, shooting" : gateHeld ? "held open (Y to close)" : "closed");
                if (keepSpinning) telemetry.addLine("Launcher kept spinning (A)");
                if (!lastVolley.isEmpty()) telemetry.addData("Last volley", lastVolley);
                telemetry.addData("Loop", "%.0f ms", loopMs);
                telemetry.addData("Time left", "%d:%02d", (int) Math.max(0, left) / 60, (int) Math.max(0, left) % 60);
                telemetry.update();
            }
        }

        turret.stop();
        shooter.stop();
        light.off();
    }

    private void rumbleBoth(int ms) {
        gamepad1.rumble(ms);
        gamepad2.rumble(ms);
    }
}
