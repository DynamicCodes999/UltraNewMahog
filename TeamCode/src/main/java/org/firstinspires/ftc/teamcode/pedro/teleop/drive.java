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
 * Competition TeleOp. One driver, everything on gamepad 1. The turret aims at our hive by itself,
 * the launcher speed follows the distance, and one press of the right trigger shoots everything.
 *
 *   Left stick        drive and strafe           Right stick X     turn
 *   Left trigger      hold for slow, precise driving (the harder you press, the slower)
 *   Right trigger     press ONCE to shoot everything. It spins up, waits until the turret is on
 *                     the up cell, opens the gate, shoots until no ball comes out, then stops.
 *                     Press again to cancel.
 *   Y                 shoot NOW: same as the right trigger but doesn't wait for the aim
 *   Right bumper      intake on/off
 *   Left bumper       hold to spit balls out
 *   A                 keep the launcher spinning (so the next shot fires right away)
 *   X                 turret auto-aim on/off
 *   Dpad left/right   turn the turret by hand (auto-aim takes over again when you let go)
 *   Dpad up/down      last shot was short/long (fixes the RPM at that distance, saved)
 *   Back (hold 1 s)   the turret is pointing straight forward now (re-zero it)
 *
 * Before start: X blue, B red. After an auto, it starts on the auto's alliance and position.
 * Gamepad light: green ready to shoot, yellow sees our hive, red no tags.
 * Rumbles: short when the turret locks on, long when a volley is done, two pulses at 1:00 left,
 * three at 0:20 left.
 */
@TeleOp(name = "drive")
public class drive extends LinearOpMode {

    // Drive
    static final double SLOW_MIN = 0.35;            // left trigger all the way = 35% speed

    // Turret
    static final double MANUAL_TURRET_POWER = 0.5;
    static final double REZERO_HOLD_SEC = 1.0;

    // Launcher speed from distance
    static final double BALL_FLIGHT_SEC = 0.35;      // corrects the distance while driving toward or away
    static final double NO_DISTANCE_RPM = 2450;      // when the distance is unknown (drivetest's speed)
    static final double HOLD_DISTANCE_SEC = 2.0;     // keep the last camera distance this long
    // Launcher PIDF from drivetest (Shooter's default P is 65; drivetest was tuned to 14)
    static final double LAUNCHER_P = 14.0, LAUNCHER_I = 0.0, LAUNCHER_D = 0.0, LAUNCHER_F = 11.7;

    // One-press volley, timed like drivetest. The gate opens 2 s after the launcher is at speed
    // (Shooter.GATE_OPEN_WAIT_SEC) and stays open 1 s after feeding stops (Shooter.GATE_CLOSE_DELAY_SEC),
    // so it's open at least 2 s, closes 1.5 s after the last ball, and at most 5 s.
    static final double FEED_MIN_SEC = 1.0;
    static final double NO_BALL_SEC = 0.5;
    static final double FEED_MAX_SEC = 4.0;
    static final double BALL_DIP_RPM = 150;          // launcher this far below target = a ball went out

    // Match clock
    static final double TELEOP_SEC = 120;

    private enum Shot { IDLE, WAITING, FIRING }

    private static String turretWord(Turret.State s) {
        switch (s) {
            case LOCKED: return "locked on";
            case COAST: return "lost the tags, coasting";
            case ODOMETRY: return "aiming from odometry";
            case HOLD: return "holding";
            case SEARCH: return "searching";
            case MANUAL: return "moved by hand";
            default: return "auto-aim off";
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
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        Alliance alliance = PoseStorage.alliance != null ? PoseStorage.alliance : Alliance.RED;
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags, if the tilt is set up
        RobotMotion motion = new RobotMotion(hardwareMap);
        Turret turret = new Turret(hardwareMap, "axon");
        Shooter shooter = new Shooter(hardwareMap);
        shooter.setLauncherPidf(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F);
        ShotTable table = new ShotTable();

        // After an auto: start where it ended (used once).
        boolean fromAuto = PoseStorage.isFresh();
        if (fromAuto) {
            turret.startFrom(PoseStorage.turretAngleDeg);   // the turret isn't forward after an auto
            motion.setPose(PoseStorage.lastPose);
            PoseStorage.consume();
        }

        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            motion.update();

            telemetry.addLine(fromAuto ? "Starting where the auto ended. Don't move the turret by hand."
                    : "Point the turret straight forward, then press start.");
            telemetry.addData("Alliance", alliance + ". X blue, B red");
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED"
                    : tracker.hasTarget() ? "sees our hive" : "no tags in view");
            if (!shooter.hasGate()) telemetry.addLine("No \"gate\" servo in the config, so the gate is off.");
            telemetry.addLine();
            telemetry.addLine("RT shoot all (again to cancel). Y shoot now, no aim wait.");
            telemetry.addLine("RB intake on/off. Hold LB spit out. Hold LT slow.");
            telemetry.addLine("A keep launcher spinning. X auto-aim on/off.");
            telemetry.addLine("Dpad L/R turret by hand. Dpad up/down shot short/long.");
            telemetry.update();
        }
        if (isStopRequested()) return;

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
        boolean wasLocked = false;
        boolean lastRT = false;
        ElapsedTime backHeld = new ElapsedTime();
        boolean backWasDown = false, rezeroed = false;

        double distance = Double.NaN;
        String distanceSource = "none";
        ElapsedTime sinceCameraDistance = new ElapsedTime();
        double lastShotDistance = Double.NaN;
        String lastLearn = "";

        Shot shot = Shot.IDLE;
        boolean forced = false;
        ElapsedTime feedTimer = new ElapsedTime();
        ElapsedTime sinceBall = new ElapsedTime();
        boolean wasDip = false;
        int ballsOut = 0;
        String lastVolley = "";

        while (opModeIsActive()) {
            // ---------------- Drive ----------------
            double slow = 1.0 - (1.0 - SLOW_MIN) * gamepad1.left_trigger;
            double x = Math.pow(gamepad1.left_stick_x, 3) * slow;
            double y = -Math.pow(gamepad1.left_stick_y, 3) * slow;
            double turn = Math.pow(gamepad1.right_stick_x, 3) * slow;
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

            // ---------------- Turret ----------------
            if (gamepad1.xWasPressed()) {
                tracking = !tracking;
                gamepad1.rumble(150);
            }
            turret.setTrackingEnabled(tracking);
            double manual = 0;
            if (gamepad1.dpad_left) manual = -MANUAL_TURRET_POWER;
            else if (gamepad1.dpad_right) manual = MANUAL_TURRET_POWER;

            // Back held 1 s: the turret is pointing forward now
            if (gamepad1.back && !backWasDown) { backHeld.reset(); rezeroed = false; }
            if (gamepad1.back && !rezeroed && backHeld.seconds() >= REZERO_HOLD_SEC) {
                turret.rezero();
                rezeroed = true;
                gamepad1.rumble(400);
            }
            backWasDown = gamepad1.back;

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

            // ---------------- Intake, launcher ----------------
            if (gamepad1.rightBumperWasPressed()) {
                intakeOn = !intakeOn;
                gamepad1.rumble(150);
            }
            if (gamepad1.aWasPressed()) {
                keepSpinning = !keepSpinning;
                gamepad1.rumble(150);
            }

            // ---------------- One-press volley ----------------
            boolean rt = gamepad1.right_trigger > 0.5;
            boolean rtPressed = rt && !lastRT;
            lastRT = rt;
            boolean yPressed = gamepad1.yWasPressed();

            if (rtPressed && shot != Shot.IDLE) {
                shot = Shot.IDLE;                       // pressed again: cancel
                lastVolley = "cancelled";
                gamepad1.rumble(300);
            } else if (rtPressed || (yPressed && shot != Shot.FIRING)) {
                shot = Shot.WAITING;
                forced = yPressed;
                gamepad1.rumble(150);
            }

            if (shot == Shot.WAITING) {
                boolean go;
                if (forced) {
                    go = shooter.isAtSpeed();           // only wait for the launcher speed
                    if (go) shooter.skipWarmUp();
                } else {
                    go = shooter.isReadyToFeed() && aimOk;
                }
                if (go) {
                    shot = Shot.FIRING;
                    feedTimer.reset();
                    sinceBall.reset();
                    wasDip = false;
                    ballsOut = 0;
                    lastShotDistance = shotDistance;
                    gamepad1.rumble(100);
                }
            }
            if (shot == Shot.FIRING && shooter.isFeeding()) {
                boolean dip = shooter.getLauncherRpm() < targetRpm - BALL_DIP_RPM;
                if (dip && !wasDip) { ballsOut++; sinceBall.reset(); }
                wasDip = dip;
                boolean noMoreBalls = feedTimer.seconds() >= FEED_MIN_SEC && sinceBall.seconds() >= NO_BALL_SEC;
                if (noMoreBalls || feedTimer.seconds() >= FEED_MAX_SEC) {
                    shot = Shot.IDLE;                   // done: Shooter closes the gate 1 s later
                    lastVolley = ballsOut + " out";
                    gamepad1.rumble(500);
                }
            }

            shooter.setTargetRpm(targetRpm);
            shooter.setSpinning(keepSpinning || shot != Shot.IDLE);
            shooter.setFeeding(shot == Shot.FIRING);
            shooter.setIntaking(intakeOn || shot == Shot.WAITING);   // stage balls under the gate while spinning up
            shooter.setEjecting(gamepad1.left_bumper);
            shooter.update();

            // ---------------- Shot table: last shot short/long ----------------
            double learnAt = Double.isNaN(lastShotDistance) ? shotDistance : lastShotDistance;
            if (gamepad1.dpadUpWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasShort(learnAt);
                table.save();
                lastLearn = String.format(Locale.US, "short from %.0f in, +%.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad1.dpadDownWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasLong(learnAt);
                table.save();
                lastLearn = String.format(Locale.US, "long from %.0f in, -%.0f RPM", learnAt, ShotTable.STEP_RPM);
            }

            // ---------------- Feedback: rumble and light ----------------
            if (locked && !wasLocked) gamepad1.rumble(150);
            wasLocked = locked;

            double left = TELEOP_SEC - matchTimer.seconds();
            if (!rumbled60 && left <= 60) { rumbled60 = true; gamepad1.rumbleBlips(2); }
            if (!rumbled20 && left <= 20) { rumbled20 = true; gamepad1.rumbleBlips(3); }

            boolean ready = aimOk && (shooter.isReadyToFeed() || !shooter.isSpinning());
            if (aimNeeded && aimOk) gamepad1.setLedColor(0, 255, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else if (tracker.hasTarget()) gamepad1.setLedColor(255, 200, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else gamepad1.setLedColor(255, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);

            // ---------------- Telemetry ----------------
            String why = aimNeeded ? tracker.shotBlockReason() : null;
            if (why == null && aimNeeded && !turret.isSteadyOnTarget()) why = "turret not on target yet";
            String status;
            if (gamepad1.left_bumper) status = "Spitting balls out";
            else if (shot == Shot.FIRING) status = "SHOOTING, " + ballsOut + " out so far";
            else if (shot == Shot.WAITING) {
                if (!shooter.isReadyToFeed() && !forced) status = "Spinning up, shoots when ready";
                else if (forced) status = "Spinning up, shoots as soon as it's at speed";
                else status = "Waiting to shoot: " + why + ". Y shoots now.";
            } else if (ready && aimNeeded) status = "Ready to shoot";
            else status = "Driving";
            telemetry.addLine(status);
            if (turret.safetyStop() != null) telemetry.addLine("TURRET STOPPED: " + turret.safetyStop());
            if (turret.atRangeLimit()) telemetry.addLine("The hive is past the turret's range. Turn the robot.");
            telemetry.addLine();

            double ang = turret.getAngleDeg();
            telemetry.addData("Turret", "%s, %.0f deg %s", tracking ? turretWord(turret.getState()) : "auto-aim off (X)",
                    Math.abs(ang), ang >= 0 ? "left" : "right");
            telemetry.addData("Hive", !tracker.isConnected() ? "camera not connected"
                    : tracker.hasTarget() ? (why == null ? "in view, OK to shoot" : "in view, " + why) : "not in view");
            telemetry.addData("Launcher", "%s, %.0f of %.0f RPM", !shooter.isSpinning() ? "off"
                            : shooter.isReadyToFeed() ? "ready" : shooter.isAtSpeed() ? "at speed, settling" : "spinning up",
                    shooter.getLauncherRpm(), targetRpm);
            telemetry.addData("Distance", Double.isNaN(distance) ? "unknown"
                    : String.format(Locale.US, "%.0f in (%s)", distance, distanceSource));
            telemetry.addData("Intake", gamepad1.left_bumper ? "spitting out" : shooter.isFeeding() ? "feeding the launcher"
                    : intakeOn ? "on" : "off");
            if (keepSpinning) telemetry.addLine("Launcher kept spinning (A)");
            if (!lastVolley.isEmpty()) telemetry.addData("Last volley", lastVolley);
            if (!lastLearn.isEmpty()) telemetry.addData("Last shot fix", lastLearn);
            telemetry.addData("Time left", "%d:%02d", (int) Math.max(0, left) / 60, (int) Math.max(0, left) % 60);
            telemetry.update();
        }

        turret.stop();
        shooter.stop();
    }
}
