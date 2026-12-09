package org.firstinspires.ftc.teamcode.pedro.teleop;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayDeque;
import java.util.List;
import java.util.Locale;

/**
 * Shoot-while-moving test. Drive past the hive, shoot, and have a spotter mark where each ball
 * went. Tune the numbers live until balls land while driving like they do standing still.
 *
 * How it aims while moving (all from the Pinpoint's speed, so the Pinpoint has to work):
 *   - Sideways: the ball keeps the robot's sideways speed, so the turret aims ahead of the hive
 *     (the lead). More lead = lower ball speed, higher gain, or more release delay.
 *   - Toward / away: driving toward the hive adds speed to the ball, so the launcher is set for a
 *     shorter distance (distance minus speed x flight time). Flight time = distance / ball speed
 *     + release delay. Slower ball speed = bigger correction.
 *   - Turning: the turret already cancels the robot's turn (same as drive).
 *
 * GAMEPAD 1 (driver)
 *   Sticks            drive (hold right trigger for 40% speed, for steady test runs)
 *   Left trigger      hold to shoot: spins up, opens the gate once at speed, closes when you let go
 *   Right bumper      intake on/off           Left bumper (hold)   spit out
 *   A                 keep the launcher spinning
 *   Y                 lead on/off (to compare)
 *   B                 launcher speed: from the distance (with the moving correction) or fixed 2250
 *   X                 turret auto-aim on/off  Dpad left/right      turret by hand
 *   Back (hold 1 s)   the turret is pointing straight forward now (re-zero it)
 *
 * GAMEPAD 2 (spotter)
 *   Mark each ball in the order they land:
 *     A hit,  X missed left,  B missed right,  right trigger long,  left trigger short,  Y skip
 *     (left and right as seen from the robot looking at the hive)
 *   Dpad up/down      ball speed +/- 10 in/s
 *   Dpad left/right   release delay -/+ 0.02 s
 *   Bumpers           lead gain -/+ 0.1 (left -, right +)
 *
 * The screen adds up the marks into "lead too little / too much" and "toward correction too
 * little / too much" (only balls shot while actually moving count) and says which way to turn
 * the numbers. Every marked ball goes into /sdcard/FIRST/data/move_shoot_log.csv.
 * Once it works, copy the numbers into the OpMode that should shoot on the move.
 *
 * Before start: X blue, B red.
 */
@TeleOp(name = "MoveShootTest", group = "test")
public class MoveShootTest extends LinearOpMode {

    // Drive
    static final double MAX_DRIVE_POWER = 1.0, MAX_TURN_POWER = 1.0;
    static final double SLOW_DRIVE_POWER = 0.4;   // right trigger held
    static final double RB_FEEDER_RPM = 60;
    static final double SHOOT_FEEDER_RPM = 400;   // same as drive and drive split

    // Turret
    static final double MANUAL_TURRET_POWER = 0.5;
    static final double REZERO_HOLD_SEC = 1.0;

    // Starting numbers (tuned live on gamepad 2)
    static final double START_BALL_SPEED_IN_PER_SEC = 300;   // Turret's default
    static final double START_LEAD_GAIN = 1.0;
    static final double START_RELEASE_DELAY_SEC = 0.10;
    static final double BALL_SPEED_STEP = 10, GAIN_STEP = 0.1, DELAY_STEP = 0.02;

    // Launcher
    static final double FIXED_RPM = 2250;
    static final double NO_DISTANCE_RPM = 2250;
    static final double HOLD_DISTANCE_SEC = 2.0;

    // Gate
    static final int GATE_AT_SPEED_LOOPS = 3;
    static final double GATE_EXTRA_WAIT_SEC = 0.25;
    static final double BALL_DIP_RPM = 150;

    /** A ball only counts toward the tuning advice if the robot moved at least this fast that way. */
    static final double MOVING_IN_PER_SEC = 10;
    static final int MAX_UNMARKED = 8;
    static final double TELEMETRY_MS = 100;

    /** What things were like when one ball left. */
    private static class Ball {
        double t, toward, across, turnDps, distance, shotDistance, rpmTarget, rpmActual, leadDeg, turretErr;
        boolean leadOn, fromDistance, locked;
        double ballSpeed, gain, delay;
    }

    private final ArrayDeque<Ball> unmarked = new ArrayDeque<>();
    private int hits = 0, marked = 0;
    private int leadLittle = 0, leadMuch = 0, towardLittle = 0, towardMuch = 0, stillMiss = 0;
    private String lastMark = "";
    private String logNote = "";

    @Override
    public void runOpMode() {
        DcMotor leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        Alliance alliance = PoseStorage.alliance != null ? PoseStorage.alliance : Alliance.RED;
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags
        RobotMotion motion = new RobotMotion(hardwareMap);
        Turret turret = new Turret(hardwareMap, "axon");
        turret.setForwardWhenLost(true);
        Shooter shooter = new Shooter(hardwareMap);
        Plow plow = new Plow(hardwareMap, false);
        shooter.setDirectGate(true);
        shooter.setPauseBetweenBalls(false);
        shooter.setHoldFeedSpeed(true);
        shooter.setFeederShootRpm(SHOOT_FEEDER_RPM);
        ShotTable table = new ShotTable();

        // Wheels after RobotMotion: Pedro's setup switches them to FLOAT (same fix as drive).
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        while (opModeInInit()) {
            if (gamepad1.xWasPressed() | gamepad2.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed() | gamepad2.bWasPressed()) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            motion.update();
            telemetry.addLine("Shoot-while-moving test. Point the turret straight forward, then start.");
            telemetry.addData("Alliance", alliance + ". X blue, B red");
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED"
                    : tracker.hasTarget() ? "sees our hive" : "no tags in view");
            telemetry.addData("Pinpoint", motion.hasOdometry() ? "OK"
                    : "NOT FOUND: no robot speed, so no lead and no moving correction");
            telemetry.addData("Turret", Turret.isServoSetUp() ? "set up" : "NOT SET UP, run TurretServoTune");
            telemetry.addLine();
            telemetry.addLine("Gamepad 1: drive, LT hold to shoot, Y lead on/off, B RPM mode.");
            telemetry.addLine("Gamepad 2: mark balls (A hit, X left, B right, RT long, LT short, Y skip).");
            telemetry.addLine("Gamepad 2: dpad up/down ball speed, left/right delay, bumpers gain.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        plow.up();
        PoseStorage.alliance = alliance;
        for (Gamepad g : new Gamepad[]{gamepad1, gamepad2}) {
            g.xWasPressed(); g.aWasPressed(); g.yWasPressed(); g.bWasPressed();
            g.rightBumperWasPressed(); g.leftBumperWasPressed();
            g.dpadUpWasPressed(); g.dpadDownWasPressed(); g.dpadLeftWasPressed(); g.dpadRightWasPressed();
        }

        double ballSpeed = START_BALL_SPEED_IN_PER_SEC, gain = START_LEAD_GAIN, delay = START_RELEASE_DELAY_SEC;
        boolean leadOn = true, fromDistance = true;
        boolean tracking = true, intakeOn = false, keepSpinning = false;
        boolean firing = false, wasDip = false;
        boolean lastLt2 = false, lastRt2 = false;
        int atSpeedLoops = 0, ballsThisVolley = 0;
        ElapsedTime atSpeedTimer = new ElapsedTime();
        ElapsedTime backHeld = new ElapsedTime();
        boolean backWasDown = false, rezeroed = false;
        double distance = Double.NaN;
        String distanceSource = "none";
        ElapsedTime sinceCameraDistance = new ElapsedTime();
        double prevRpm = 0;
        Ball lastBall = null;
        ElapsedTime clock = new ElapsedTime();

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        ElapsedTime telemetryTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        double loopMs = 0;
        int lastLed = -1;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            loopMs = 0.9 * loopMs + 0.1 * loopTimer.milliseconds();
            loopTimer.reset();

            // ---------------- Gamepad 1 ----------------
            if (gamepad1.xWasPressed()) { tracking = !tracking; gamepad1.rumble(150); }
            if (gamepad1.yWasPressed()) { leadOn = !leadOn; gamepad1.rumble(150); }
            if (gamepad1.bWasPressed()) { fromDistance = !fromDistance; gamepad1.rumble(150); }
            if (gamepad1.aWasPressed()) { keepSpinning = !keepSpinning; gamepad1.rumble(150); }
            if (gamepad1.rightBumperWasPressed()) { intakeOn = !intakeOn; gamepad1.rumble(150); }
            boolean lt = gamepad1.left_trigger > 0.5;
            boolean ejecting = gamepad1.left_bumper;

            double drivePower = gamepad1.right_trigger > 0.5 ? SLOW_DRIVE_POWER : MAX_DRIVE_POWER;
            double turnPower = gamepad1.right_trigger > 0.5 ? SLOW_DRIVE_POWER : MAX_TURN_POWER;
            double x = Math.pow(gamepad1.left_stick_x, 3) * drivePower;
            double y = -Math.pow(gamepad1.left_stick_y, 3) * drivePower;
            double turn = Math.pow(gamepad1.right_stick_x, 3) * turnPower;
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

            double manual = 0;
            if (gamepad1.dpad_left) manual = -MANUAL_TURRET_POWER;
            else if (gamepad1.dpad_right) manual = MANUAL_TURRET_POWER;
            boolean back = gamepad1.back;
            if (back && !backWasDown) { backHeld.reset(); rezeroed = false; }
            if (back && !rezeroed && backHeld.seconds() >= REZERO_HOLD_SEC) {
                turret.rezero();
                rezeroed = true;
                gamepad1.rumble(400);
            }
            backWasDown = back;

            // ---------------- Gamepad 2: tuning ----------------
            if (gamepad2.dpadUpWasPressed()) ballSpeed += BALL_SPEED_STEP;
            if (gamepad2.dpadDownWasPressed()) ballSpeed = Math.max(50, ballSpeed - BALL_SPEED_STEP);
            if (gamepad2.dpadRightWasPressed()) delay += DELAY_STEP;
            if (gamepad2.dpadLeftWasPressed()) delay = Math.max(0, delay - DELAY_STEP);
            if (gamepad2.rightBumperWasPressed()) gain += GAIN_STEP;
            if (gamepad2.leftBumperWasPressed()) gain = Math.max(0, gain - GAIN_STEP);

            // ---------------- Gamepad 2: mark balls ----------------
            boolean lt2 = gamepad2.left_trigger > 0.5, rt2 = gamepad2.right_trigger > 0.5;
            String mark = null;
            if (gamepad2.aWasPressed()) mark = "hit";
            else if (gamepad2.xWasPressed()) mark = "left";
            else if (gamepad2.bWasPressed()) mark = "right";
            else if (rt2 && !lastRt2) mark = "long";
            else if (lt2 && !lastLt2) mark = "short";
            else if (gamepad2.yWasPressed()) mark = "skip";
            lastLt2 = lt2;
            lastRt2 = rt2;
            if (mark != null) {
                if (unmarked.isEmpty()) {
                    lastMark = "no ball waiting to be marked";
                } else {
                    markBall(unmarked.removeFirst(), mark);
                    gamepad2.rumble(100);
                }
            }

            // ---------------- Sense and aim ----------------
            turret.setLead(leadOn, ballSpeed, gain, delay);
            turret.setTrackingEnabled(tracking);
            motion.update();
            tracker.update();
            turret.update(tracker, motion, manual);
            boolean locked = turret.getState() == Turret.State.LOCKED;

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
            double toward = turret.getSpeedTowardTarget(motion);   // + = closing in
            double across = turret.getSpeedAcrossTarget(motion);   // + = to the right
            double flightSec = Double.isNaN(distance) ? 0 : distance / ballSpeed + delay;
            double shotDistance = Double.isNaN(distance) ? Double.NaN
                    : Math.max(12, distance - (leadOn ? toward * flightSec : 0));
            double targetRpm = !fromDistance ? FIXED_RPM
                    : Double.isNaN(shotDistance) ? NO_DISTANCE_RPM : table.rpmFor(shotDistance);
            shooter.setTargetRpm(targetRpm);

            // ---------------- Shooting: hold LT ----------------
            boolean spinning = keepSpinning || lt;
            atSpeedLoops = (spinning && shooter.isAtSpeed()) ? atSpeedLoops + 1 : 0;
            if (atSpeedLoops == 1) atSpeedTimer.reset();
            boolean warmedUp = atSpeedLoops >= GATE_AT_SPEED_LOOPS && atSpeedTimer.seconds() >= GATE_EXTRA_WAIT_SEC;
            if (!lt) {
                firing = false;
            } else if (!firing && warmedUp) {
                firing = true;
                ballsThisVolley = 0;
                wasDip = false;
            }
            double rpmNow = shooter.getLauncherRpm();
            if (firing) {
                boolean dip = rpmNow < targetRpm - BALL_DIP_RPM;
                if (dip && !wasDip) {
                    Ball b = new Ball();
                    b.t = clock.seconds();
                    b.toward = toward; b.across = across; b.turnDps = motion.getYawRateDegPerSec();
                    b.distance = distance; b.shotDistance = shotDistance;
                    b.rpmTarget = targetRpm; b.rpmActual = prevRpm;   // the speed just before the dip
                    b.leadDeg = turret.getLeadDeg(); b.turretErr = turret.getErrorDeg(); b.locked = locked;
                    b.leadOn = leadOn; b.fromDistance = fromDistance;
                    b.ballSpeed = ballSpeed; b.gain = gain; b.delay = delay;
                    unmarked.addLast(b);
                    while (unmarked.size() > MAX_UNMARKED) unmarked.removeFirst();
                    lastBall = b;
                    ballsThisVolley++;
                }
                wasDip = dip;
            }
            prevRpm = rpmNow;

            shooter.setSpinning(spinning);
            shooter.setFeeding(firing);
            shooter.setStaging(false);
            shooter.setIntaking(intakeOn && !lt);
            shooter.setStageFeeder(true);
            shooter.setStageFeederRpm(RB_FEEDER_RPM);
            shooter.setEjecting(ejecting);
            shooter.setGateHeldOpen(false);
            shooter.update();

            int r, g, b;
            if (firing) { r = 0; g = 255; b = 0; }
            else if (tracker.hasTarget()) { r = 255; g = 200; b = 0; }
            else { r = 255; g = 0; b = 0; }
            int led = (r << 16) | (g << 8) | b;
            if (led != lastLed) {
                lastLed = led;
                gamepad1.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
                gamepad2.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
            }

            // ---------------- Telemetry ----------------
            if (telemetryTimer.milliseconds() >= TELEMETRY_MS) {
                telemetryTimer.reset();
                telemetry.addLine(firing ? "SHOOTING, " + ballsThisVolley + " out (let go of LT to stop)"
                        : lt ? "Spinning up" : "Driving");
                if (!motion.hasOdometry()) telemetry.addLine("No Pinpoint: no lead, no moving correction.");
                if (turret.atRangeLimit()) telemetry.addLine("The hive is past the turret's range. Turn the robot.");
                telemetry.addLine();
                telemetry.addData("Moving", "%.0f in/s toward the hive, %.0f in/s %s, turning %.0f deg/s",
                        toward, Math.abs(across), across >= 0 ? "right" : "left", motion.getYawRateDegPerSec());
                telemetry.addData("Lead", leadOn ? String.format(Locale.US, "%.1f deg %s (Y off)",
                        Math.abs(turret.getLeadDeg()), turret.getLeadDeg() >= 0 ? "left" : "right") : "OFF (Y on)");
                telemetry.addData("Turret", "%s, %.1f deg off", locked ? "locked on" : turret.getState().toString().toLowerCase(Locale.US),
                        turret.getErrorDeg());
                telemetry.addData("Distance", Double.isNaN(distance) ? "unknown"
                        : String.format(Locale.US, "%.0f in (%s), shoots like %.0f in", distance, distanceSource, shotDistance));
                telemetry.addData("Launcher", "%.0f of %.0f RPM (%s, B to switch)", rpmNow, targetRpm,
                        fromDistance ? "from the distance" : "fixed");
                telemetry.addLine();
                telemetry.addData("Ball speed", "%.0f in/s (gp2 dpad up/down)", ballSpeed);
                telemetry.addData("Release delay", "%.2f s (gp2 dpad left/right)", delay);
                telemetry.addData("Lead gain", "%.1f (gp2 bumpers)", gain);
                telemetry.addLine();
                telemetry.addData("To mark", unmarked.isEmpty() ? "none" : unmarked.size() + " balls (oldest first)");
                if (!lastMark.isEmpty()) telemetry.addData("Last mark", lastMark);
                if (lastBall != null) telemetry.addData("Last ball", "%.0f in/s toward, %.0f in/s across, lead %.1f, %.0f RPM",
                        lastBall.toward, lastBall.across, lastBall.leadDeg, lastBall.rpmActual);
                telemetry.addData("Hits", "%d of %d marked", hits, marked);
                telemetry.addData("Sideways", advice(leadLittle, leadMuch, "lead",
                        "more lead: lower ball speed or raise gain", "less lead: raise ball speed or lower gain"));
                telemetry.addData("Toward/away", advice(towardLittle, towardMuch, "correction",
                        "lower ball speed", "raise ball speed"));
                if (stillMiss > 0) telemetry.addData("Missed standing still", "%d (aim or shot table, not the moving math)", stillMiss);
                if (!logNote.isEmpty()) telemetry.addLine(logNote);
                telemetry.addData("Loop", "%.0f ms", loopMs);
                telemetry.update();
            }
        }
        shooter.stop();
    }

    /** Turns a miss into tuning advice and writes the ball to the log. */
    private void markBall(Ball b, String result) {
        if (!result.equals("skip")) {
            marked++;
            if (result.equals("hit")) hits++;
        }
        boolean movedAcross = Math.abs(b.across) >= MOVING_IN_PER_SEC;
        boolean movedToward = Math.abs(b.toward) >= MOVING_IN_PER_SEC;
        String note = "";
        if (b.leadOn && (result.equals("left") || result.equals("right")) && movedAcross) {
            // The ball drifts the way the robot was going. Landing on that side = not enough lead.
            boolean sameSideAsMotion = result.equals("right") == (b.across > 0);
            if (sameSideAsMotion) { leadLittle++; note = ", lead too little"; }
            else { leadMuch++; note = ", lead too much"; }
        } else if (b.leadOn && (result.equals("long") || result.equals("short")) && movedToward) {
            // Driving toward the hive makes it go long unless corrected. Long = not corrected enough.
            boolean longWhileClosing = result.equals("long") == (b.toward > 0);
            if (longWhileClosing) { towardLittle++; note = ", toward correction too little"; }
            else { towardMuch++; note = ", toward correction too much"; }
        } else if (!result.equals("hit") && !result.equals("skip") && !movedAcross && !movedToward) {
            stillMiss++;
        }
        lastMark = result + note;
        writeLog(b, result);
    }

    private static String advice(int little, int much, String what, String fixLittle, String fixMuch) {
        if (little + much == 0) return "no moving misses yet";
        String s = String.format(Locale.US, "%d %s too little, %d too much", little, what, much);
        if (little >= much + 2) return s + ". Try " + fixLittle;
        if (much >= little + 2) return s + ". Try " + fixMuch;
        return s;
    }

    private void writeLog(Ball b, String result) {
        try {
            File f = new File(AppUtil.ROBOT_DATA_DIR, "move_shoot_log.csv");
            //noinspection ResultOfMethodCallIgnored
            f.getParentFile().mkdirs();
            boolean header = !f.exists() || f.length() == 0;
            try (FileWriter w = new FileWriter(f, true)) {
                if (header) w.write("time_s,result,lead_on,ball_speed,lead_gain,release_delay_s,toward_in_s,across_right_in_s,"
                        + "turn_deg_s,distance_in,shot_distance_in,rpm_target,rpm_actual,lead_deg,turret_err_deg,locked,rpm_mode\n");
                w.write(String.format(Locale.US, "%.1f,%s,%b,%.0f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.0f,%.0f,%.2f,%.2f,%b,%s%n",
                        b.t, result, b.leadOn, b.ballSpeed, b.gain, b.delay, b.toward, b.across, b.turnDps,
                        b.distance, b.shotDistance, b.rpmTarget, b.rpmActual, b.leadDeg, b.turretErr, b.locked,
                        b.fromDistance ? "distance" : "fixed"));
            }
            logNote = "";
        } catch (Exception e) {
            logNote = "Couldn't write the log: " + e.getMessage();
        }
    }
}
