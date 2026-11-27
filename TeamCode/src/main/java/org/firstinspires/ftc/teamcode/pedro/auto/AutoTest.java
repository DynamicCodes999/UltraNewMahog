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
import com.skeletonarmy.marrow.prompts.BooleanPrompt;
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
 *  8 CHASE POLLEN      DRIVES. Sees pollen on the floor, then goes to it: either turns to face it
 *                      and drives straight forward, or drives at it turning on the way (menu).
 *                      Run 7 first so the distances are right.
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
        CHASE_POLLEN("8 CHASE POLLEN - DRIVES to pollen the camera sees");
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
                    return t == Test.FIELD_POSITION || t == Test.FULL_ROUTE;
                })
                .prompt("start", new OptionPrompt<>("START SPOT - place the robot here", AutoSettings.StartSpot.class))
                .showIf(() -> prompter.getOrDefault("test", Test.DRIVE_STRAIGHT) == Test.FULL_ROUTE)
                .prompt("chaseHow", new OptionPrompt<>("HOW TO GO TO THE POLLEN", ChaseHow.class))
                .showIf(() -> prompter.getOrDefault("test", Test.DRIVE_STRAIGHT) == Test.CHASE_POLLEN)
                .prompt("stepMode", new BooleanPrompt("STOP AT EACH STEP? (press A to go on - easy to watch)", true))
                .showIf(() -> prompter.getOrDefault("test", Test.DRIVE_STRAIGHT) == Test.FULL_ROUTE)
                .showSummary();

        while (opModeInInit() && !prompter.isCompleted()) prompter.run();
        Test test = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
        int distance = prompter.getOrDefault("distance", 24);
        Alliance alliance = prompter.getOrDefault("alliance", Alliance.RED);
        AutoSettings.StartSpot start = prompter.getOrDefault("start", AutoSettings.StartSpot.AUDIENCE_WALL);
        stepMode = prompter.getOrDefault("stepMode", true);
        ChaseHow chaseHow = prompter.getOrDefault("chaseHow", ChaseHow.TURN_THEN_DRIVE);

        switch (test) {
            case FULL_ROUTE:
                runPathRun(alliance, start, hubs);
                break;
            case CAMERA_BALLS:
                runBallFinder(hubs);
                break;
            case CHASE_POLLEN:
                runChasePollen(chaseHow, hubs);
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
        }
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
            boolean settled = follower.velocity().linSpeed() < SmartAuto.PRETEND_SETTLED_SPEED;
            boolean done = !leg.stopHere || (settled && (!stepMode || gamepad1.aWasPressed()));
            if (pausing && leg.stopHere && settled && stepMode) {
                telemetry.addLine(">>> DONE: " + leg.name + "  -- press A for the next step");
            }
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
        if (finder.isFixed()) finder.lookAtFloor();   // bolted looking down: always ball pipeline
        while (opModeInInit()) {
            telemetry.addLine("BALL FINDER: camera only, no motors. Robot is treated as sitting at (0,0) facing +x.");
            telemetry.addData("Camera mount", finder.isFixed()
                    ? String.format("FIXED looking at the floor (pitch %.0f, %.1f in up, %.1f in fwd, %.1f in left)",
                        BallFinder.FIXED_PITCH_DEG, BallFinder.FIXED_HEIGHT_IN, BallFinder.FIXED_FORWARD_IN, BallFinder.FIXED_LEFT_IN)
                    : "on the turret" + (finder.hasTilt() ? ", tilt servo 'cameraTilt' found" : ", no tilt servo"));
            telemetry.addData("Can see the floor", finder.canSeeFloor() ? "yes" : "NO - " + finder.describe());
            telemetry.addData("Camera connected", limelight.isConnected() ? "yes" : "NO");
            telemetry.addLine("Ball pipeline = " + BallFinder.BALL_PIPELINE + " (must be a COLOR pipeline tuned to pollen in the Limelight web page).");
            if (!finder.isFixed()) telemetry.addLine("Dpad UP = look at floor, DOWN = look at hive.");
            telemetry.update();
        }
        while (opModeIsActive()) {
            if (!finder.isFixed()) {
                if (gamepad1.dpadUpWasPressed()) finder.lookAtFloor();
                if (gamepad1.dpadDownWasPressed()) finder.lookAtHive();
            }
            Pose ball = finder.update(new Pose(0, 0, 0), 0);
            telemetry.addData("Mode", finder.isLookingAtFloor() ? "FLOOR (balls)" : "HIVE (tags)");
            telemetry.addData("Camera connected", limelight.isConnected() ? "yes" : "NO");
            telemetry.addData("Camera pipeline", "%d (want %d)", finder.lastPipeline(),
                    finder.isLookingAtFloor() ? BallFinder.BALL_PIPELINE : BallFinder.HIVE_PIPELINE);
            telemetry.addData("Blobs", "%d from camera, %d big enough", finder.rawBlobs(), finder.blobsSeen());
            telemetry.addData("Last blob", finder.rawBlob());
            telemetry.addData("Result", finder.describe());
            if (ball != null) telemetry.addData("Ball (robot frame)", "%.1f in ahead, %.1f in left", ball.x(), ball.y());
            telemetry.addLine("Put a ball at a known distance and check 'ahead'. Too short/long: fix "
                    + (finder.isFixed() ? "FIXED_HEIGHT_IN / FIXED_PITCH_DEG." : "CAMERA_HEIGHT_IN / PITCH_DOWN_DEG."));
            telemetry.addLine("Ball dead ahead should say ~0 in left; if not, fix " + (finder.isFixed() ? "FIXED_YAW_DEG." : "the turret angle."));
            telemetry.update();
        }
        limelight.stop();
    }

    // ---------------- CHASE POLLEN (camera + driving) ----------------
    enum ChaseHow {
        TURN_THEN_DRIVE("TURN to face it, then drive straight forward"),
        DRIVE_AT_IT("DRIVE at it, turning on the way (faster)");
        final String label;
        ChaseHow(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    /** Robot center stops this far from the ball (about half the robot length = bumper touching it). */
    public static double CHASE_STOP_FROM_CENTER_IN = 9;
    public static double CHASE_POWER = 0.5;
    /** Must see the ball this many pictures in a row before going (ignores one-frame flickers). */
    public static int CHASE_FRAMES_TO_TRUST = 3;
    /** Turn is done when facing the ball within this, for CHASE_TURN_SETTLE_SEC. */
    public static double CHASE_TURN_TOL_DEG = 3, CHASE_TURN_SETTLE_SEC = 0.25;
    /** While driving: move the target if the camera sees the ball this much elsewhere... */
    public static double CHASE_RETARGET_IN = 3;
    /** ...but only while the ball is farther than this (closer, it drops out of the camera's view). */
    public static double CHASE_STOP_LOOKING_IN = 20;
    public static double CHASE_RETARGET_EVERY_SEC = 0.3;

    private enum ChaseStep { LOOK, TURN, CHECK, DRIVE, THERE, STOPPED }

    private void runChasePollen(ChaseHow how, List<LynxModule> hubs) {
        Follower follower;
        try { follower = Constants.create(hardwareMap); } catch (Exception e) { follower = null; }
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();
        BallFinder finder = new BallFinder(hardwareMap, limelight);
        if (follower == null || !finder.canSeeFloor()) {
            while (opModeInInit()) {
                if (follower == null) telemetry.addLine("PEDRO NOT TUNED: Constants.create() returned null.");
                if (!finder.canSeeFloor()) telemetry.addLine("CAMERA CAN'T SEE THE FLOOR: " + finder.describe());
                telemetry.update();
            }
            limelight.stop();
            return;
        }
        AutoDrive drive = new AutoDrive(follower);
        drive.setMaxPower(CHASE_POWER);
        follower.setPose(new Pose(72, 72, 0));         // pretend we're in the middle of the field
        finder.lookAtFloor();

        while (opModeInInit()) {
            telemetry.addLine("CHASE POLLEN: the robot WILL DRIVE to pollen it sees (up to "
                    + (int) BallFinder.MAX_BALL_DISTANCE_IN + " in away).");
            telemetry.addData("How", how);
            telemetry.addLine("Put one pollen in front of the robot, clear the space, press START.");
            telemetry.addLine("B = stop and hold.  A = look for the next pollen after it gets there.");
            telemetry.addData("Camera sees", finder.describe());
            finder.update(follower.pose(), 0);
            telemetry.update();
        }
        if (isStopRequested()) { limelight.stop(); return; }

        ChaseStep step = ChaseStep.LOOK;
        String last = "looking for pollen";
        Pose ball = null;
        int seenInARow = 0;
        ElapsedTime stepTimer = new ElapsedTime(), turnGood = new ElapsedTime(), retarget = new ElapsedTime();
        int chases = 0;
        drive.holdHere();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();
            Pose here = follower.pose();
            Pose seen = finder.update(here, 0);
            seenInARow = seen != null ? seenInARow + 1 : 0;

            if (gamepad1.bWasPressed() && step != ChaseStep.STOPPED) {
                drive.holdHere();
                step = ChaseStep.STOPPED;
                last = "B pressed: stopped (A = look again)";
            }

            switch (step) {
                case LOOK:
                    if (seen != null && seenInARow >= CHASE_FRAMES_TO_TRUST) {
                        ball = seen;
                        if (how == ChaseHow.TURN_THEN_DRIVE) {
                            follower.hold(new Pose(here.x(), here.y(), facing(here, ball)));
                            step = ChaseStep.TURN;
                            turnGood.reset();
                            last = String.format(Locale.US, "saw pollen %.0f in away, %.0f deg: turning to face it",
                                    here.distance(ball), Math.toDegrees(angleWrap(facing(here, ball) - here.heading())));
                        } else {
                            driveToBall(drive, here, ball);
                            step = ChaseStep.DRIVE;
                            retarget.reset();
                            last = String.format(Locale.US, "saw pollen %.0f in away: driving at it", here.distance(ball));
                        }
                        stepTimer.reset();
                    }
                    break;
                case TURN: {
                    double err = Math.abs(Math.toDegrees(angleWrap(facing(here, ball) - here.heading())));
                    if (err > CHASE_TURN_TOL_DEG) turnGood.reset();
                    if (turnGood.seconds() > CHASE_TURN_SETTLE_SEC) {
                        step = ChaseStep.CHECK;      // now it's dead ahead: take a better look
                        stepTimer.reset();
                        last = "facing it: taking a better look";
                    } else if (stepTimer.seconds() > 3) {
                        step = ChaseStep.CHECK;
                        stepTimer.reset();
                        last = String.format(Locale.US, "turn didn't finish (%.0f deg off): going anyway", err);
                    }
                    break;
                }
                case CHECK:
                    // Straight ahead the distance is most accurate. Use the newest look if there is one.
                    if (seen != null) ball = seen;
                    if (seen != null || stepTimer.seconds() > 0.5) {
                        if (seen == null) last = "lost it after turning: driving to where it was";
                        else last = String.format(Locale.US, "pollen %.0f in straight ahead: driving forward", here.distance(ball));
                        driveToBall(drive, here, ball);
                        step = ChaseStep.DRIVE;
                        retarget.reset();
                        stepTimer.reset();
                    }
                    break;
                case DRIVE:
                    if (seen != null && here.distance(seen) > CHASE_STOP_LOOKING_IN
                            && seen.distance(ball) > CHASE_RETARGET_IN
                            && retarget.seconds() > CHASE_RETARGET_EVERY_SEC) {
                        ball = seen;
                        driveToBall(drive, here, ball);
                        retarget.reset();
                        last = "pollen is somewhere else than first thought: re-aimed";
                    }
                    if (drive.isStuck()) {
                        drive.holdHere();
                        step = ChaseStep.THERE;
                        last = "STUCK on the way (blocked?): stopped. A = look again";
                    } else if (drive.arrived()) {
                        drive.holdHere();
                        chases++;
                        step = ChaseStep.THERE;
                        last = String.format(Locale.US, "GOT THERE in %.1f s (chase %d). A = look for the next pollen",
                                stepTimer.seconds(), chases);
                    }
                    break;
                case THERE:
                case STOPPED:
                    if (gamepad1.aWasPressed()) {
                        step = ChaseStep.LOOK;
                        ball = null;
                        last = "looking for pollen";
                    }
                    break;
            }

            telemetry.addData("Step", step);
            telemetry.addData("Last", last);
            telemetry.addData("How", how);
            telemetry.addData("Camera", finder.describe());
            if (ball != null) {
                telemetry.addData("Pollen", "%.1f in away, %.0f deg to turn",
                        here.distance(ball), Math.toDegrees(angleWrap(facing(here, ball) - here.heading())));
            }
            telemetry.addData("Robot", "(%.1f, %.1f) %.0f deg", here.x(), here.y(), Math.toDegrees(here.heading()));
            telemetry.addLine("Stops short / goes past the pollen? Fix 7 CAMERA BALLS numbers first, then CHASE_STOP_FROM_CENTER_IN.");
            telemetry.update();
        }
        follower.stop();
        limelight.stop();
    }

    private static double facing(Pose from, Pose to) {
        return Math.atan2(to.y() - from.y(), to.x() - from.x());
    }

    private static double angleWrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    /** Drive so the robot ends facing the ball with its front bumper at it. */
    private static void driveToBall(AutoDrive drive, Pose here, Pose ball) {
        double dir = facing(here, ball);
        double back = Math.min(CHASE_STOP_FROM_CENTER_IN, here.distance(ball));
        drive.goTo(new Pose(ball.x() - back * Math.cos(dir), ball.y() - back * Math.sin(dir), dir), CHASE_POWER);
    }

    // ---------------- LINE / WEAVER / STUCK ----------------
    /** FULL ROUTE: wait for A at every stop (pretend shoot / pretend grab). */
    private boolean stepMode = true;

    /** BLOCKED RECOVERY: after this many stucks on one leg, stop and wait for A. */
    public static int MAX_STUCK_PER_LEG = 3;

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
                    ? "Drives forward slowly. Put a box in the way: STUCK -> back off -> re-plan. 3 stucks = gives up (A = retry)."
                    : "Drives " + distance + " in forward, then back. Repeats. Check the end error.");
            telemetry.addLine("Clear space " + (distance + 12) + " in in front of the robot.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        boolean forward = true;
        drive.goTo(b);
        int legs = 0, stucks = 0, stuckThisLeg = 0;
        boolean backingOff = false, givenUp = false;
        String lastEnd = "-";
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();

            if (givenUp) {
                // Blocked too many times on this leg: wait for the person to clear the way
                if (gamepad1.aWasPressed()) {
                    givenUp = false;
                    stuckThisLeg = 0;
                    drive.goTo(forward ? b : a);
                    lastEnd = "A pressed: trying again";
                }
            } else if (backingOff) {
                // Finish backing off, THEN re-plan (never re-plan while still moving back)
                if (drive.arrived() && follower.velocity().linSpeed() < SmartAuto.PRETEND_SETTLED_SPEED) {
                    backingOff = false;
                    drive.goTo(forward ? b : a);
                    lastEnd += " -> re-planned" + (drive.lastUsedWeaver() ? " AROUND it" : " (straight, same way)");
                }
            } else if (test == Test.BLOCKED_RECOVERY && drive.isStuck()) {
                stucks++;
                stuckThisLeg++;
                if (stuckThisLeg > MAX_STUCK_PER_LEG) {
                    drive.holdHere();
                    givenUp = true;
                    lastEnd = "STUCK " + stuckThisLeg + " times on this leg: GAVE UP. Clear the way, press A";
                } else {
                    boolean marked = drive.markBlockedAhead();
                    drive.backOff(SmartAuto.BACK_OFF_IN);
                    backingOff = true;
                    lastEnd = "STUCK #" + stucks + ": backing off"
                            + (marked ? ", will go around it" : " (blocked at the target: will retry the same way)");
                }
            } else if (drive.arrived() && !drive.isDriving()) {
                stuckThisLeg = 0;
                Pose p = follower.pose(), t = forward ? b : a;
                lastEnd = String.format(Locale.US, "leg %d end error: %.2f in, %.1f deg", ++legs,
                        p.distance(t), Math.toDegrees(p.heading() - t.heading()));
                forward = !forward;
                drive.goTo(forward ? b : a);
            }

            Pose p = follower.pose();
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Going", (forward ? "forward" : "back")
                    + (givenUp ? "  - GAVE UP (press A)" : backingOff ? "  - BACKING OFF" : drive.isStuck() ? "  - STUCK" : ""));
            if (test == Test.BLOCKED_RECOVERY)
                telemetry.addData("Getting closer?", "%.1f in to go", drive.distanceToTarget());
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
