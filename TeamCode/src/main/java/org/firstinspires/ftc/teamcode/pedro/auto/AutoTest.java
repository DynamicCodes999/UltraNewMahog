package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.prompts.ValuePrompt;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

import java.util.List;
import java.util.Locale;

/**
 * AutoTest: test the auto ONE PIECE AT A TIME. Pick a test in INIT (dpad up/down, A).
 * Listed in the order to run them. Only "6 BALL COUNTING" turns on intake/feeder/launcher;
 * every other test only drives (or doesn't move at all).
 *
 *  1 FIELD POSITION    No motors. PUSH the robot by hand. Checks the Pinpoint position, which
 *                      field zone it's in, distance to flowers/park, and when the auto would leave
 *                      to park. Needs Pedro set up in Constants.
 *  2 DRIVE STRAIGHT    Drives forward X in and back, over and over, shows the stopping error.
 *                      Checks that Pedro is tuned.
 *  3 FULL ROUTE        Drives the whole route on the real field: preloads at the start spot ->
 *                      GARDEN -> back to the same spot -> flower -> same spot -> loading zone. Pretend shoot/grab = it
 *                      just stops. Checks the FieldMap spots (does it reach the flowers?).
 *  4 AVOID OBSTACLE    Drive straight with a pretend obstacle in the middle; it must go around.
 *                      Checks the path planner (Marrow Weaver).
 *  5 BLOCKED RECOVERY  Drives forward slowly; block it with your foot or a box. It should say
 *                      STUCK, back off and re-plan. Checks stuck detection.
 *  6 BALL COUNTING     MECHANISMS ON, no driving. RB intake, LT launcher, hold RT feed. Checks the
 *                      robot can tell when it shot a ball / grabbed a ball.
 *  7 CAMERA BALLS      Camera only. Finds pollen on the floor (needs color pipeline 1 + a camera
 *                      that can see the floor).
 *  8 TAG POSITION FIX  Only the TURRET moves (it tracks the hive). Robot on a start spot: shows
 *                      where the camera puts each cell's tag sticker on the field (type those
 *                      into FieldMap *_TAGS_UP / _DOWN), and how far off odometry is. Push it to
 *                      other spots: the "odometry off by" number should stay under ~1 in.
 */
@Autonomous(name = "AutoTest", group = "auto")
public class AutoTest extends LinearOpMode {

    enum Test {
        FIELD_POSITION("1 FIELD POSITION - push by hand, checks position + zones"),
        DRIVE_STRAIGHT("2 DRIVE STRAIGHT - forward/back, checks Pedro tuning"),
        FULL_ROUTE("3 FULL ROUTE - drives the scrimmage route, checks field spots"),
        AVOID_OBSTACLE("4 AVOID OBSTACLE - must drive around a pretend obstacle"),
        BLOCKED_RECOVERY("5 BLOCKED RECOVERY - block it, it should back off + re-plan"),
        BALL_COUNTING("6 BALL COUNTING - MECHANISMS ON, counts shots + grabs"),
        CAMERA_BALLS("7 CAMERA BALLS - camera finds pollen on the floor"),
        TAG_FIX("8 TAG POSITION FIX - measure the tag spots, check the fix");
        final String label;
        Test(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Prompter prompter = new Prompter(this);
        prompter.prompt("test", new OptionPrompt<>("WHICH TEST? (numbers = order to run them)", Test.class))
                .prompt("distance", new ValuePrompt<>("HOW FAR TO DRIVE (in) - clear this much space in front", Integer.class, 12, 72, 24, 6))
                .showIf(() -> {
                    Test t = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
                    return t == Test.DRIVE_STRAIGHT || t == Test.AVOID_OBSTACLE || t == Test.BLOCKED_RECOVERY;
                })
                .prompt("alliance", new OptionPrompt<>("ALLIANCE", Alliance.RED, Alliance.BLUE))
                .showIf(() -> {
                    Test t = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
                    return t == Test.FIELD_POSITION || t == Test.FULL_ROUTE || t == Test.TAG_FIX;
                })
                .prompt("start", new OptionPrompt<>("START SPOT - place the robot here", AutoSettings.StartSpot.class))
                .showIf(() -> {
                    Test t = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
                    return t == Test.FULL_ROUTE || t == Test.TAG_FIX;
                })
                .showSummary();

        while (opModeInInit() && !prompter.isCompleted()) prompter.run();
        Test test = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
        int distance = prompter.getOrDefault("distance", 24);
        Alliance alliance = prompter.getOrDefault("alliance", Alliance.RED);
        AutoSettings.StartSpot start = prompter.getOrDefault("start", AutoSettings.StartSpot.AUDIENCE_WALL);

        switch (test) {
            case FULL_ROUTE:
                runPathRun(alliance, start, hubs);
                break;
            case CAMERA_BALLS:
                runBallFinder(hubs);
                break;
            case DRIVE_STRAIGHT:
            case AVOID_OBSTACLE:
            case BLOCKED_RECOVERY:
                runDriveTest(test, distance, hubs);
                break;
            case BALL_COUNTING:
                runBallCounter(hubs);
                break;
            case FIELD_POSITION:
                runZones(alliance, hubs);
                break;
            case TAG_FIX:
                runTagFix(alliance, start, hubs);
                break;
        }
    }

    // ---------------- TAG POSITION FIX (only the turret moves) ----------------
    private void runTagFix(Alliance alliance, AutoSettings.StartSpot start, List<LynxModule> hubs) {
        Follower follower;
        try { follower = Constants.create(hardwareMap); } catch (Exception e) { follower = null; }
        com.pedropathing.localization.Localizer odo = follower == null ? null : follower.localizer;
        FieldMap map = new FieldMap(alliance);
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        RobotMotion motion = new RobotMotion(hardwareMap, follower);
        Turret turret = new Turret(hardwareMap, "axon");
        TagPoseFix fix = new TagPoseFix(map);

        while (opModeInInit()) {
            if (odo == null) telemetry.addLine("PEDRO NOT SET UP: Constants.create() returned null.");
            telemetry.addLine("Put the robot EXACTLY on the " + alliance + " " + start + " start spot,");
            telemetry.addLine("turret facing straight forward. Press START: only the turret moves.");
            telemetry.addData("Turret encoder", turret.hasEncoder() ? "found" : "MISSING: the fix needs it");
            telemetry.update();
        }
        if (isStopRequested() || odo == null) return;
        Pose startPose = map.start(start);
        odo.setPose(startPose);
        double[] hive = map.hiveCenter();
        turret.setHiveFieldPosition(hive[0], hive[1]);

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            odo.update();
            motion.update();
            tracker.update();
            turret.update(tracker, motion, 0);
            Pose p = odo.pose();
            double speed = Math.hypot(odo.velocity().vx, odo.velocity().vy);
            fix.update(tracker, turret, p, speed, motion.getYawRateDegPerSec());

            telemetry.addLine("MEASURE: robot still on the start spot. Write down the RED numbers for");
            telemetry.addLine("the cell that's UP, tip the hive by hand, wait 2 s, write down the other.");
            telemetry.addData("Pose (odometry)", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Up cell", "%s %s", tracker.getUpCell(), tracker.isTipConfirmed() ? "(confirmed)" : "(NOT confirmed)");
            for (HiveTracker.Cell c : HiveTracker.Cell.values()) {
                boolean up = c == tracker.getUpCell();
                double[] m = fix.measureCell(tracker, turret, startPose, c);
                double[] cur = map.toRed(map.tagSpot(c, up)[0], map.tagSpot(c, up)[1]);
                if (m == null) {
                    telemetry.addData(c + " cell", "%d tags, not good enough to measure", tracker.view(c).tagCount);
                } else {
                    double[] red = map.toRed(m[0], m[1]);
                    telemetry.addData(c + (up ? " UP" : " DOWN"), "RED {%.1f, %.1f}  (FieldMap has {%.1f, %.1f}, %d tags, %.0f in away)",
                            red[0], red[1], cur[0], cur[1], tracker.view(c).tagCount, tracker.view(c).rangeIn);
                }
            }
            telemetry.addData("Spots measured", FieldMap.TAG_SPOTS_MEASURED ? "YES (fix is ON in autos)"
                    : "no: set FieldMap.TAG_SPOTS_MEASURED = true after typing them in");
            telemetry.addLine("CHECK: push the robot somewhere else and let it sit. 'odometry agrees'");
            telemetry.addLine("or a fix under ~1 in = good. Bigger = re-measure or check the camera offsets.");
            fix.addTelemetry(telemetry);
            turret.addTelemetry(telemetry);
            telemetry.update();
        }
        turret.stop();
    }

    // ---------------- PATH RUN (drive only) ----------------
    private static class Leg {
        final String name; final Pose pose; final double power; final boolean rollThrough; final boolean stopHere;
        Leg(String n, Pose p, double pw, boolean r, double stop) { name = n; pose = p; power = pw; rollThrough = r; stopHere = stop > 0; }
    }

    private void runPathRun(Alliance alliance, AutoSettings.StartSpot startSpot, List<LynxModule> hubs) {
        Follower follower;
        try { follower = Constants.create(hardwareMap); } catch (Exception e) { follower = null; }
        if (follower == null) {
            while (opModeInInit()) {
                telemetry.addLine("PEDRO NOT TUNED: Constants.create() returned null. Tune Pedro first.");
                telemetry.update();
            }
            return;
        }
        FieldMap map = new FieldMap(alliance);
        AutoDrive drive = new AutoDrive(follower);
        drive.addObstacle(map.frameZone());
        drive.setShortcutZone(map.underHiveZone());
        drive.setShortcutAllowed(true);   // same rule as the autos: under the hive only if clearly faster
        double fast = 0.6, slow = SmartAuto.INTAKE_POWER;

        // Your route: preloads from the start spot (4 of 8) -> GARDEN -> back to the SAME spot,
        // shoot (8 = TIP) -> nearest flower -> same spot, shoot -> park in the loading zone.
        // The turret aims at whichever cell is up, so every shot is from the same spot.
        AutoSettings.Flower garden = AutoSettings.Flower.GARDEN;
        Pose shootSpot = map.start(startSpot);
        AutoSettings.Flower flower =
                map.flower(AutoSettings.Flower.ALLIANCE_WALL).distance(shootSpot)
                        <= map.flower(AutoSettings.Flower.SCORING_SIDE).distance(shootSpot)
                        ? AutoSettings.Flower.ALLIANCE_WALL : AutoSettings.Flower.SCORING_SIDE;
        Pose parkA = map.park(AutoSettings.ParkSpot.A), parkB = map.park(AutoSettings.ParkSpot.B);
        Pose park = shootSpot.distance(parkA) <= shootSpot.distance(parkB) ? parkA : parkB;

        Leg[] legs = {
                new Leg("PRETEND shoot 4 preloads (4 of the 8 needed to tip)", null, 0, false, 1),
                new Leg("to the GARDEN (rolling)", map.flowerApproach(garden), fast, true, 0),
                new Leg("garden pickup + PRETEND intake", map.flower(garden), slow, false, 1),
                new Leg("back to the same spot + PRETEND shoot (8 = TIP)", shootSpot, fast, false, 1),
                new Leg("to " + flower + " (rolling)", map.flowerApproach(flower), fast, true, 0),
                new Leg("creep into " + flower + " + PRETEND intake", map.flower(flower), slow, false, 1),
                new Leg("back to the same spot + PRETEND shoot (4 of the next 8)", shootSpot, fast, false, 1),
                new Leg("park in the loading zone", park, fast, false, 0),
        };

        follower.setPose(map.start(startSpot));
        while (opModeInInit()) {
            telemetry.addLine("PATH RUN: DRIVE ONLY, every mechanism is off.");
            telemetry.addData("Place robot on", "%s %s start", alliance, startSpot);
            for (Leg l : legs) telemetry.addLine("  - " + l.name);
            telemetry.update();
        }
        if (isStopRequested()) return;
        follower.setPose(map.start(startSpot));

        ElapsedTime clock = new ElapsedTime(), legTimer = new ElapsedTime();
        int i = 0;
        boolean pausing = false;
        if (legs[0].pose != null) drive.goTo(legs[0].pose, legs[0].power, legs[0].rollThrough); else pausing = true;
        while (opModeIsActive() && i < legs.length) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();
            Leg leg = legs[i];
            if (!pausing && (leg.pose == null || drive.arrived())) {
                pausing = true;
                legTimer.reset();
                if (!leg.rollThrough) drive.holdHere();
            }
            // Pretend shoot/grab = "come to a full stop" (an event, not a timer)
            boolean done = !leg.stopHere || follower.velocity().linSpeed() < SmartAuto.PRETEND_SETTLED_SPEED;
            if (pausing && done) {
                i++;
                pausing = false;
                if (i < legs.length) {
                    if (legs[i].pose != null) drive.goTo(legs[i].pose, legs[i].power, legs[i].rollThrough);
                    else { pausing = true; legTimer.reset(); }
                }
            }
            Pose p = follower.pose();
            telemetry.addData("Time", "%.1f s", clock.seconds());
            telemetry.addData("Leg", "%d/%d  %s%s", Math.min(i + 1, legs.length), legs.length,
                    i < legs.length ? legs[i].name : "done", pausing ? "  (pausing)" : "");
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Path", "%s (planned in %.0f ms)", drive.note(), drive.lastPlanMs());
            telemetry.update();
        }
        while (opModeIsActive()) {   // hold at park
            follower.update();
            telemetry.addData("DONE", "route finished in %.1f s", clock.seconds());
            telemetry.update();
        }
        follower.stop();
    }

    private static Pose nearestShootSpot(FieldMap map, Pose from) {
        Pose a = map.shootSpot(org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Cell.AUDIENCE, false);
        Pose f = map.shootSpot(org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Cell.FAR, false);
        return from.distance(a) <= from.distance(f) ? a : f;
    }

    // ---------------- BALL FINDER (camera only) ----------------
    private void runBallFinder(List<LynxModule> hubs) {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(BallFinder.HIVE_PIPELINE);
        limelight.start();
        BallFinder finder = new BallFinder(hardwareMap, limelight);
        while (opModeInInit()) {
            telemetry.addLine("BALL FINDER: camera only, no motors. Robot is treated as sitting at (0,0) facing +x.");
            telemetry.addData("Tilt servo 'cameraTilt'", finder.hasTilt() ? "found" : "not found (fixed camera)");
            telemetry.addData("Can see the floor", finder.canSeeFloor() ? "yes" : "NO: the camera points up at the hive");
            telemetry.addLine("Dpad UP = look at floor (ball pipeline " + BallFinder.BALL_PIPELINE + "), DOWN = look at hive.");
            telemetry.update();
        }
        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()) finder.lookAtFloor();
            if (gamepad1.dpadDownWasPressed()) finder.lookAtHive();
            Pose ball = finder.update(new Pose(0, 0, 0), 0);
            telemetry.addData("Mode", finder.isLookingAtFloor() ? "FLOOR (balls)" : "HIVE (tags)");
            telemetry.addData("Result", finder.describe());
            if (ball != null) telemetry.addData("Ball (robot frame)", "%.1f in ahead, %.1f in left", ball.x(), ball.y());
            telemetry.addLine("Put a ball at a known distance and check the numbers. If off, fix CAMERA_HEIGHT_IN / PITCH_DOWN_DEG.");
            telemetry.update();
        }
        limelight.stop();
    }

    // ---------------- LINE / WEAVER / STUCK ----------------
    private void runDriveTest(Test test, int distance, List<LynxModule> hubs) {
        Follower follower;
        try { follower = Constants.create(hardwareMap); } catch (Exception e) { follower = null; }
        if (follower == null) {
            while (opModeInInit()) {
                telemetry.addLine("PEDRO NOT TUNED: Constants.create() returned null.");
                telemetry.addLine("Run the Pinpoint + Foresight tuners first, or pick FIELD POSITION, BALL COUNTING or CAMERA BALLS.");
                telemetry.update();
            }
            return;
        }
        AutoDrive drive = new AutoDrive(follower);
        Pose a = new Pose(72, 72, 0);                  // pretend we're in the middle of the field
        Pose b = new Pose(72 + distance, 72, 0);
        follower.setPose(a);
        if (test == Test.AVOID_OBSTACLE) drive.addObstacle(new CircleZone(new Point(72 + distance / 2.0, 72), 5));
        drive.setMaxPower(test == Test.BLOCKED_RECOVERY ? 0.4 : 0.7);

        while (opModeInInit()) {
            telemetry.addData("Test", test);
            telemetry.addLine(test == Test.AVOID_OBSTACLE
                    ? "Drives " + distance + " in forward and back, going AROUND a pretend 10 in circle in the middle."
                    : test == Test.BLOCKED_RECOVERY
                    ? "Drives forward slowly. Block it: watch for STUCK -> back off -> re-plan."
                    : "Drives " + distance + " in forward, then back. Repeats. Check the end error.");
            telemetry.addLine("Clear space " + (distance + 12) + " in in front of the robot.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        boolean forward = true;
        drive.goTo(b);
        int legs = 0, stucks = 0;
        String lastEnd = "-";
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();

            if (test == Test.BLOCKED_RECOVERY && drive.isStuck()) {
                stucks++;
                drive.markBlockedAhead();
                drive.backOff(AutoDrive.STUCK_OBSTACLE_RADIUS_IN / 2);
                lastEnd = "STUCK #" + stucks + ": backed off, will re-plan around it";
                while (opModeIsActive() && !drive.arrived()) { follower.update(); drive.update(); }
                drive.goTo(forward ? b : a);
            } else if (drive.arrived() && !drive.isDriving()) {
                Pose p = follower.pose(), t = forward ? b : a;
                lastEnd = String.format(Locale.US, "leg %d end error: %.2f in, %.1f deg", ++legs,
                        p.distance(t), Math.toDegrees(p.heading() - t.heading()));
                forward = !forward;
                drive.goTo(forward ? b : a);
            }

            Pose p = follower.pose();
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Going", forward ? "forward" : "back");
            telemetry.addData("Path", drive.lastUsedWeaver() ? "Weaver (around obstacles)" : "straight line");
            telemetry.addData("Obstacles", drive.obstacles().size());
            telemetry.addData("Speed", "%.1f in/s  (learned avg %.0f)", follower.velocity().linSpeed(), drive.learnedAvgSpeed());
            telemetry.addData("Last", lastEnd);
            if (!drive.note().isEmpty()) telemetry.addData("Note", drive.note());
            telemetry.update();
        }
        follower.stop();
    }

    // ---------------- BALL COUNTER ----------------
    private void runBallCounter(List<LynxModule> hubs) {
        Shooter shooter = new Shooter(hardwareMap);
        BallCounter counter = new BallCounter(hardwareMap);
        while (opModeInInit()) {
            telemetry.addLine("RB intake on/off, LT launcher on/off, hold RT = feed (shoot).");
            telemetry.addLine("Dpad UP = reset count to 3.  Watch 'shots' go up once per ball.");
            telemetry.update();
        }
        double minRpm = 0;
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (gamepad1.rightBumperWasPressed()) shooter.setIntaking(!shooter.isIntaking());
            if (gamepad1.leftTriggerWasPressed()) shooter.setSpinning(!shooter.isSpinning());
            if (gamepad1.dpadUpWasPressed()) counter.set(BallCounter.PRELOADS);
            shooter.setTargetRpm(2450);
            shooter.setFeeding(gamepad1.right_trigger > 0.5);
            shooter.update();
            counter.update(shooter);

            double rpm = shooter.getLauncherRpm();
            if (!shooter.isFeeding()) minRpm = rpm; else minRpm = Math.min(minRpm, rpm);
            telemetry.addData("Count", counter.describe());
            telemetry.addData("Loaded sensor", !counter.hasLoadedSensor() ? "not configured ('loadedSensor')"
                    : (counter.isLoaded() ? "BALL WAITING  " : "empty  ") + counter.loadedColorText());
            telemetry.addData("Grab detection", counter.grabMethod()
                    + (counter.hasSensor() ? (counter.sensorSeesBall() ? "  (BALL NOW)" : "  (clear)") : ""));
            telemetry.addData("Launcher", "%.0f / %.0f RPM   lowest while feeding %.0f (dip %.0f)",
                    rpm, shooter.getTargetRpm(), minRpm, shooter.getTargetRpm() - minRpm);
            telemetry.addData("Shot = dip bigger than", "%.0f RPM (BallCounter.SHOT_DIP_RPM)", BallCounter.SHOT_DIP_RPM);
            telemetry.addData("Intake", "%.2f A  (normal %.2f A)  %.0f RPM", shooter.isIntaking() ? shooter.getIntakeAmps() : 0,
                    counter.ampsBase(), shooter.getIntakeRpm());
            telemetry.addData("Grab = current above normal by", "%.2f A (BallCounter.GRAB_AMPS_ABOVE_BASE)", BallCounter.GRAB_AMPS_ABOVE_BASE);
            shooter.addTelemetry(telemetry);
            telemetry.update();
        }
        shooter.stop();
    }

    // ---------------- ZONES + TIME ----------------
    private void runZones(Alliance alliance, List<LynxModule> hubs) {
        // Uses the localizer from whatever you set up in Constants.create().
        com.pedropathing.localization.Localizer pinpoint;
        try {
            Follower f = Constants.create(hardwareMap);
            pinpoint = f == null ? null : f.localizer;
        } catch (Exception e) { pinpoint = null; }
        FieldMap map = new FieldMap(alliance);
        AutoSettings.StartSpot start = AutoSettings.StartSpot.AUDIENCE_WALL;
        Zone audienceHalf = map.partnerZone(AutoSettings.PartnerSide.AUDIENCE_HALF);
        Zone farHalf = map.partnerZone(AutoSettings.PartnerSide.FAR_HALF);
        Zone hive = map.hiveZone();

        while (opModeInInit()) {
            if (pinpoint == null) telemetry.addLine("PEDRO NOT SET UP: Constants.create() returned null. Finish the Pedro setup first.");
            telemetry.addLine("Place the robot on the " + alliance + " AUDIENCE-WALL start spot, then press START.");
            telemetry.addLine("Then push it around by hand.");
            telemetry.update();
        }
        if (isStopRequested() || pinpoint == null) return;
        pinpoint.setPose(map.start(start));
        ElapsedTime clock = new ElapsedTime();
        double avgSpeed = AutoDrive.START_AVG_SPEED_IN_PER_SEC;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            pinpoint.update();
            Pose p = pinpoint.pose();
            PolygonZone robot = new PolygonZone(FieldMap.ROBOT_LENGTH_IN, FieldMap.ROBOT_WIDTH_IN);
            robot.setPosition(p.x(), p.y());
            robot.setRotation(p.heading());
            Point center = new Point(p.x(), p.y());

            Pose parkA = map.park(AutoSettings.ParkSpot.A), parkB = map.park(AutoSettings.ParkSpot.B);
            double toParkA = p.distance(parkA) * 1.15 / avgSpeed + AutoDrive.SETTLE_SEC + 2;

            telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Time left", "%.1f s", Math.max(0, SmartAuto.AUTO_LENGTH_SEC - clock.seconds()));
            telemetry.addData("Park A", "%.0f in away, needs %.1f s %s", p.distance(parkA), toParkA,
                    Math.max(0, SmartAuto.AUTO_LENGTH_SEC - clock.seconds()) <= toParkA ? "-> SMARTAUTO WOULD LEAVE FOR PARK NOW" : "");
            telemetry.addData("Park B", "%.0f in away", p.distance(parkB));
            telemetry.addData("In audience half", robot.isInside(audienceHalf) ? "YES" : "no");
            telemetry.addData("In far half", robot.isInside(farHalf) ? "YES" : "no");
            telemetry.addData("Touching hive keep-out", robot.isInside(hive) ? "YES" : "no");
            for (AutoSettings.Flower f : AutoSettings.Flower.values()) {
                telemetry.addData(f.toString(), "%.0f in away", center.distanceTo(new Point(map.flower(f).x(), map.flower(f).y())));
            }
            telemetry.update();
        }
    }
}
