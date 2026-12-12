package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.RobotSettings;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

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
 * Tests the auto one piece at a time. Pick a test in INIT with the dpad and A.
 * Run them in number order. Only tests 6 and 9 turn on the intake, feeder and launcher.
 *
 * 1 Field position:   no motors, push the robot by hand. Shows the Pinpoint position, which zone
 *                     it's in, how far the flowers and park are, and when the auto would leave to park.
 * 2 Drive straight:   drives forward and back over and over and shows how far off each stop is.
 * 3 Full route:       drives the whole route on a real field. Shooting and grabbing are pretend
 *                     (it just stops), so this checks the FieldMap spots.
 * 4 Avoid obstacle:   drives around a pretend obstacle. Checks the path planner.
 * 5 Blocked recovery: block it with a box or your foot. It should back off and go around.
 * 6 Ball counting:    mechanisms on, no driving. Checks shot and grab counting.
 * 7 Camera balls:     camera only. Finds pollen on the floor (needs color pipeline 1).
 * 8 Chase pollen:     drives to each pollen the camera sees, and turns to look around when it
 *                     sees none. Run 7 first.
 * 9 Full route + systems: the full route for real. Shoots the preloads, picks up at the garden
 *                     and a flower with the intake, and shoots each load. Run 3 and 6 first.
 */
@Autonomous(name = "AutoTest", group = "auto", preselectTeleOp = "drive")
public class AutoTest extends LinearOpMode {

    enum Test {
        FIELD_POSITION("1 Field position (push by hand)"),
        DRIVE_STRAIGHT("2 Drive straight"),
        FULL_ROUTE("3 Full route (needs a field)"),
        AVOID_OBSTACLE("4 Avoid obstacle"),
        BLOCKED_RECOVERY("5 Blocked recovery"),
        BALL_COUNTING("6 Ball counting (mechanisms on)"),
        CAMERA_BALLS("7 Camera balls (no driving)"),
        CHASE_POLLEN("8 Chase pollen (drives)"),
        FULL_ROUTE_SYSTEMS("9 Full route + systems (shoots for real)");
        final String label;
        Test(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Prompter prompter = new Prompter(this);
        prompter.prompt("test", new OptionPrompt<>("Which test?", Test.class))
                .prompt("distance", new ValuePrompt<>("How far to drive (in)? Clear this much space in front.", Integer.class, 12, 72, 24, 6))
                .showIf(() -> {
                    Test t = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
                    return t == Test.DRIVE_STRAIGHT || t == Test.AVOID_OBSTACLE || t == Test.BLOCKED_RECOVERY;
                })
                .prompt("alliance", new OptionPrompt<>("Alliance", Alliance.RED, Alliance.BLUE))
                .showIf(() -> {
                    Test t = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
                    return t == Test.FIELD_POSITION || t == Test.FULL_ROUTE || t == Test.FULL_ROUTE_SYSTEMS;
                })
                .prompt("start", new OptionPrompt<>("Start spot (put the robot here)", AutoSettings.StartSpot.class))
                .showIf(() -> {
                    Test t = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
                    return t == Test.FULL_ROUTE || t == Test.FULL_ROUTE_SYSTEMS;
                })
                .prompt("chaseHow", new OptionPrompt<>("How should it go to the pollen?", ChaseHow.class))
                .showIf(() -> prompter.getOrDefault("test", Test.DRIVE_STRAIGHT) == Test.CHASE_POLLEN)
                .prompt("stepMode", new BooleanPrompt("Wait for A after each stop?", true))
                .showIf(() -> {
                    Test t = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
                    return t == Test.FULL_ROUTE || t == Test.FULL_ROUTE_SYSTEMS;
                })
                .showSummary();

        while (opModeInInit() && !prompter.isCompleted()) prompter.run();
        Test test = prompter.getOrDefault("test", Test.DRIVE_STRAIGHT);
        int distance = prompter.getOrDefault("distance", 24);
        Alliance alliance = prompter.getOrDefault("alliance", Alliance.RED);
        PoseStorage.alliance = alliance;   // drive starts on the same alliance
        AutoSettings.StartSpot start = prompter.getOrDefault("start", AutoSettings.StartSpot.AUDIENCE_WALL);
        stepMode = prompter.getOrDefault("stepMode", true);
        ChaseHow chaseHow = prompter.getOrDefault("chaseHow", ChaseHow.TURN_THEN_DRIVE);

        switch (test) {
            case FULL_ROUTE:
                runFullRoute(alliance, start, hubs);
                break;
            case FULL_ROUTE_SYSTEMS:
                runFullRouteSystems(alliance, start, hubs);
                break;
            case CAMERA_BALLS:
                runCameraBalls();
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
                runFieldPosition(alliance, hubs);
                break;
        }
    }

    private Follower makeFollower() {
        try { return Constants.create(hardwareMap); } catch (Exception e) { return null; }
    }

    /** Shown in INIT when Constants.create() returns null. */
    private void waitWithPedroMissing() {
        while (opModeInInit()) {
            telemetry.addLine("Pedro isn't set up (Constants.create() returned null).");
            telemetry.addLine("Run the Pinpoint and Foresight tuners first.");
            telemetry.update();
        }
    }

    private static String inches(Pose p) {
        return String.format(Locale.US, "x %.1f, y %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    // ================= 3 FULL ROUTE =================

    private static class Leg {
        final String name; final Pose pose; final double power; final boolean rollThrough; final boolean stopHere;
        final int plow;   // 1 = fold the plow down here, -1 = fold it up, 0 = leave it
        Leg(String n, Pose p, double pw, boolean r, boolean stop) { this(n, p, pw, r, stop, 0); }
        Leg(String n, Pose p, double pw, boolean r, boolean stop, int plw) { name = n; pose = p; power = pw; rollThrough = r; stopHere = stop; plow = plw; }
    }

    /** Drive to a pickup and creep in. With the plow: stop out front, plow down, creep, back out, plow up. */
    private static void addPickupLegs(java.util.List<Leg> legs, FieldMap map, AutoSettings.Flower f, String creepName, double fast, double slow) {
        boolean plow = Plow.usedAt(f);
        legs.add(new Leg("drive to " + f, map.flowerApproach(f), fast, !plow, false));
        if (plow) legs.add(new Leg("fold the plow down", null, 0, false, false, 1));
        legs.add(new Leg(creepName, map.flower(f), plow ? RobotSettings.PLOW_CREEP_POWER : slow, false, true));
        if (plow) {
            legs.add(new Leg("back out with the plow down", Plow.backOutTarget(map.flower(f), map.flower(f).heading()), RobotSettings.PLOW_BACK_OUT_POWER, false, false));
            legs.add(new Leg("fold the plow up", null, 0, false, false, -1));
        }
    }

    /** Wait for A at each stop in the full route. */
    private boolean stepMode = true;

    private void runFullRoute(Alliance alliance, AutoSettings.StartSpot startSpot, List<LynxModule> hubs) {
        Follower follower = makeFollower();
        if (follower == null) { waitWithPedroMissing(); return; }
        FieldMap map = new FieldMap(alliance);
        AutoDrive drive = new AutoDrive(follower);
        drive.addObstacle(map.frameZone());
        drive.setShortcutZone(map.underHiveZone());
        drive.setShortcutAllowed(true);   // same rule as the autos: under the hive only if it's clearly faster
        double fast = 1.0, slow = SmartAuto.INTAKE_POWER;

        // Same route as ScrimmageAuto. Every shot is from the start spot because the turret
        // aims at whichever cell is up.
        AutoSettings.Flower garden = AutoSettings.Flower.GARDEN;
        Pose shootSpot = map.start(startSpot);
        AutoSettings.Flower flower =
                map.flower(AutoSettings.Flower.ALLIANCE_WALL).distance(shootSpot)
                        <= map.flower(AutoSettings.Flower.SCORING_SIDE).distance(shootSpot)
                        ? AutoSettings.Flower.ALLIANCE_WALL : AutoSettings.Flower.SCORING_SIDE;
        Pose parkA = map.park(AutoSettings.ParkSpot.A), parkB = map.park(AutoSettings.ParkSpot.B);
        Pose park = shootSpot.distance(parkA) <= shootSpot.distance(parkB) ? parkA : parkB;

        Plow plow = new Plow(hardwareMap);
        java.util.List<Leg> legList = new java.util.ArrayList<>();
        legList.add(new Leg("shoot 4 preloads (pretend, the 3rd tips the hive)", null, 0, false, true));
        addPickupLegs(legList, map, garden, "pick up at the garden (pretend)", fast, slow);
        legList.add(new Leg("back to the start spot, shoot at the new up cell (pretend, 5 of 8)", shootSpot, fast, false, true));
        addPickupLegs(legList, map, flower, "creep into " + flower + " (pretend pickup)", fast, slow);
        legList.add(new Leg("back to the start spot, shoot (pretend, tips again)", shootSpot, fast, false, true));
        legList.add(new Leg("park in the loading zone", park, fast, false, false));
        Leg[] legs = legList.toArray(new Leg[0]);

        follower.setPose(map.start(startSpot));
        while (opModeInInit()) {
            telemetry.addLine("Full route. Drive and plow only, the other mechanisms are off.");
            telemetry.addData("Put the robot on", "%s %s", alliance, startSpot);
            telemetry.addLine();
            for (int n = 0; n < legs.length; n++) telemetry.addLine((n + 1) + ". " + legs[n].name);
            telemetry.update();
        }
        if (isStopRequested()) return;
        follower.setPose(map.start(startSpot));

        ElapsedTime clock = new ElapsedTime();
        int i = 0;
        boolean stopped = false;
        String note = "";
        if (legs[0].pose != null) drive.goTo(legs[0].pose, legs[0].power, legs[0].rollThrough); else stopped = true;
        if (legs[0].plow != 0) { if (legs[0].plow > 0) plow.down(); else plow.up(); }
        while (opModeIsActive() && i < legs.length) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();
            Leg leg = legs[i];
            boolean aPressed = gamepad1.aWasPressed();
            if (!stopped) {
                // Against the wall or the garden a little short of the spot counts as there,
                // and A skips the rest of a drive that isn't finishing.
                boolean shortStop = drive.stoppedShort() || drive.isStuck();
                if (leg.pose == null || drive.arrived() || shortStop || aPressed) {
                    stopped = true;
                    if (shortStop) note = "stopped " + inchesFrom(follower.pose(), leg.pose) + " short, counting it as there";
                    else if (aPressed && leg.pose != null && !drive.arrived()) note = "skipped with A";
                    else note = "";
                    if (!leg.rollThrough || shortStop || aPressed) drive.holdHere();
                    aPressed = false;
                }
            }
            // A pretend shot or grab is done once the robot has come to a stop.
            boolean still = follower.velocity().linSpeed() < SmartAuto.PRETEND_SETTLED_SPEED;
            boolean waitingForA = stopped && leg.stopHere && still && stepMode;
            boolean legDone = (!leg.stopHere || (still && (!stepMode || aPressed))) && (leg.plow == 0 || plow.isSettled());
            if (stopped && legDone) {
                i++;
                stopped = false;
                if (i < legs.length) {
                    if (legs[i].pose != null) drive.goTo(legs[i].pose, legs[i].power, legs[i].rollThrough);
                    else stopped = true;
                    if (legs[i].plow > 0) plow.down();
                    else if (legs[i].plow < 0) plow.up();
                }
            }

            if (waitingForA) telemetry.addLine("Done. Press A for the next step.");
            else if (!stopped) telemetry.addLine("Driving. A skips this step.");
            if (!note.isEmpty()) telemetry.addData("Last step", note);
            telemetry.addData("Step", "%d of %d: %s", Math.min(i + 1, legs.length), legs.length,
                    i < legs.length ? legs[i].name : "finished");
            telemetry.addData("Time", "%.1f s", clock.seconds());
            telemetry.addLine();
            telemetry.addData("Plow", plow.describe());
            telemetry.addData("Robot", inches(follower.pose()));
            telemetry.addData("Path", "%s (%.0f ms to plan)", drive.note(), drive.lastPlanMs());
            telemetry.update();
        }
        while (opModeIsActive()) {   // hold at park
            follower.update();
            telemetry.addData("Finished", "%.1f s", clock.seconds());
            telemetry.update();
        }
        follower.stop();
    }


    // ================= 9 FULL ROUTE + SYSTEMS =================

    /**
     * Turret range in test 9, degrees from straight forward. Small, so the cables don't get pulled.
     * Left has more room than right on this robot. From the start spot the hive is about 10 deg left.
     */
    public static double TURRET_LEFT_LIMIT_DEG = 45, TURRET_RIGHT_LIMIT_DEG = 25;
    /** Launcher alone for at least this long before the gate opens and the feeder and intake push balls. */
    public static double SPIN_UP_SEC = 1.0;
    /** Fire anyway if the launcher still isn't at speed after this long (and say so). */
    public static double SPIN_UP_MAX_SEC = 5.0;
    /** With the camera on the hive, wait up to this long for the turret to settle on the cell. */
    public static double AIM_WAIT_SEC = 1.0;
    /** A volley is over once no new shot comes for this long after the last one. */
    public static double VOLLEY_DONE_SEC = 1.0;
    /** ...or if nothing comes out at all for this long (empty or jammed). */
    public static double NO_SHOT_GIVE_UP_SEC = 2.0;
    /** Never feed longer than this in one volley. */
    public static double VOLLEY_MAX_SEC = 5.0;
    /** At a pickup spot, wait this long for a ball after getting there (less if one comes in). */
    public static double PICKUP_WAIT_SEC = 1.5;
    /** After a ball comes in, wait this long for another before moving on. */
    public static double PICKUP_MORE_SEC = 0.6;

    private enum Job { SHOOT, DRIVE, PICKUP, PARK, PLOW_DOWN, PLOW_UP }

    private static class Step9 {
        final String name; final Job job; final Pose pose; final double power; final boolean rollThrough;
        Step9(String n, Job j, Pose p, double pw, boolean r) { name = n; job = j; pose = p; power = pw; rollThrough = r; }
    }

    /** Drive to a pickup and pick up. With the plow: stop out front, plow down, creep, back out, plow up. */
    private static void addPickupSteps(java.util.List<Step9> steps, FieldMap map, AutoSettings.Flower f, double fast, double slow) {
        boolean plow = Plow.usedAt(f);
        steps.add(new Step9("drive to " + f, Job.DRIVE, map.flowerApproach(f), fast, !plow));
        if (plow) steps.add(new Step9("fold the plow down", Job.PLOW_DOWN, null, 0, false));
        steps.add(new Step9("pick up at " + f, Job.PICKUP, map.flower(f), plow ? RobotSettings.PLOW_CREEP_POWER : slow, false));
        if (plow) {
            steps.add(new Step9("back out with the plow down", Job.DRIVE, Plow.backOutTarget(map.flower(f), map.flower(f).heading()), RobotSettings.PLOW_BACK_OUT_POWER, false));
            steps.add(new Step9("fold the plow up", Job.PLOW_UP, null, 0, false));
        }
    }

    private enum Phase { DRIVING, PLOWING, SPINNING_UP, AIMING, FIRING, WAITING_FOR_BALLS, DONE_HERE }

    private void runFullRouteSystems(Alliance alliance, AutoSettings.StartSpot startSpot, List<LynxModule> hubs) {
        Follower follower = makeFollower();
        if (follower == null) { waitWithPedroMissing(); return; }
        FieldMap map = new FieldMap(alliance);
        AutoDrive drive = new AutoDrive(follower);
        drive.addObstacle(map.frameZone());
        drive.setShortcutZone(map.underHiveZone());
        drive.setShortcutAllowed(true);
        double fast = 1.0, slow = SmartAuto.INTAKE_POWER;

        Shooter shooter = new Shooter(hardwareMap);
        BallCounter counter = new BallCounter();
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        BallFinder camera = new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags
        Turret turret = new Turret(hardwareMap, "axon");
        turret.setRange(TURRET_LEFT_LIMIT_DEG, TURRET_RIGHT_LIMIT_DEG);
        RobotMotion motion = new RobotMotion(hardwareMap, follower);
        double[] hive = map.hiveCenter();
        turret.setHiveFieldPosition(hive[0], hive[1]);
        ShotSolver solver = new ShotSolver(new ShotTable());   // launcher speed from the distance, like the autos

        AutoSettings.Flower garden = AutoSettings.Flower.GARDEN;
        Pose shootSpot = map.start(startSpot);
        AutoSettings.Flower flower =
                map.flower(AutoSettings.Flower.ALLIANCE_WALL).distance(shootSpot)
                        <= map.flower(AutoSettings.Flower.SCORING_SIDE).distance(shootSpot)
                        ? AutoSettings.Flower.ALLIANCE_WALL : AutoSettings.Flower.SCORING_SIDE;
        Pose parkA = map.park(AutoSettings.ParkSpot.A), parkB = map.park(AutoSettings.ParkSpot.B);
        Pose park = shootSpot.distance(parkA) <= shootSpot.distance(parkB) ? parkA : parkB;

        Plow plow = new Plow(hardwareMap);
        java.util.List<Step9> stepList = new java.util.ArrayList<>();
        stepList.add(new Step9("shoot the 4 preloads", Job.SHOOT, null, 0, false));
        addPickupSteps(stepList, map, garden, fast, slow);
        stepList.add(new Step9("back to the start spot", Job.DRIVE, shootSpot, fast, false));
        stepList.add(new Step9("shoot what it picked up", Job.SHOOT, null, 0, false));
        addPickupSteps(stepList, map, flower, fast, slow);
        stepList.add(new Step9("back to the start spot", Job.DRIVE, shootSpot, fast, false));
        stepList.add(new Step9("shoot what it picked up", Job.SHOOT, null, 0, false));
        stepList.add(new Step9("park in the loading zone", Job.PARK, park, fast, false));
        Step9[] steps = stepList.toArray(new Step9[0]);

        follower.setPose(map.start(startSpot));
        while (opModeInInit()) {
            follower.update();
            tracker.update();
            telemetry.addLine("Full route + systems. The launcher, feeder, intake and gate run for real.");
            telemetry.addLine("Load the 4 preloads. Point the turret straight forward.");
            telemetry.addLine();
            telemetry.addData("Put the robot on", "%s %s", alliance, startSpot);
            telemetry.addData("Gate", shooter.hasGate() ? "found" : "not in the config, balls can't be held back");
            telemetry.addData("Turret", "%.0f deg left to %.0f deg right of forward, %s", TURRET_LEFT_LIMIT_DEG, TURRET_RIGHT_LIMIT_DEG,
                    turret.hasEncoder() ? "servo set up" : "NOT SET UP, run TurretServoTune");
            telemetry.addData("Camera", tracker.hasTarget() ? "sees the hive" : "can't see the hive yet");
            telemetry.addData("Camera tilt", camera.tiltStatus());
            telemetry.addData("Wait for A at each stop", stepMode ? "yes" : "no");
            telemetry.addLine();
            for (int n = 0; n < steps.length; n++) telemetry.addLine((n + 1) + ". " + steps[n].name);
            telemetry.update();
        }
        if (isStopRequested()) return;
        follower.setPose(map.start(startSpot));

        ElapsedTime clock = new ElapsedTime();
        ElapsedTime phaseTimer = new ElapsedTime();
        ElapsedTime spinTimer = new ElapsedTime();   // how long the launcher has been on
        int i = 0;
        Phase phase = Phase.DRIVING;
        boolean launcherOn = false, intakeOn = false;
        int volleyStartShots = 0, pickupStartGrabs = 0;
        String status = "starting", note = "";
        boolean waitingForA = false;
        boolean started = false;

        while (opModeIsActive() && i < steps.length) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();
            motion.update();
            tracker.update();
            turret.update(tracker, motion, 0);
            boolean aPressed = gamepad1.aWasPressed();
            Step9 step = steps[i];

            // ---- start a step ----
            if (!started) {
                started = true;
                waitingForA = false;
                phaseTimer.reset();
                switch (step.job) {
                    case SHOOT:
                        if (!launcherOn) { launcherOn = true; spinTimer.reset(); }
                        phase = Phase.SPINNING_UP;
                        break;
                    case PLOW_DOWN:
                    case PLOW_UP:
                        drive.holdHere();
                        if (step.job == Job.PLOW_DOWN) plow.down(); else plow.up();
                        phase = Phase.PLOWING;
                        break;
                    case DRIVE:
                    case PICKUP:
                    case PARK:
                        intakeOn = step.job != Job.PARK || intakeOn;   // keep the intake on while moving so balls stay in
                        // Spin the launcher up on the way back to shoot, so it's ready on arrival.
                        boolean nextIsShot = i + 1 < steps.length && steps[i + 1].job == Job.SHOOT;
                        if (nextIsShot && !launcherOn) { launcherOn = true; spinTimer.reset(); }
                        if (!nextIsShot) launcherOn = false;
                        drive.goTo(step.pose, step.power, step.rollThrough);
                        phase = Phase.DRIVING;
                        break;
                }
            }

            // ---- run the step ----
            boolean feeding = false;
            boolean stepDone = false;
            switch (phase) {
                case DRIVING: {
                    boolean shortStop = drive.stoppedShort() || drive.isStuck();
                    if (drive.arrived() || shortStop || aPressed) {
                        note = shortStop ? "stopped " + inchesFrom(follower.pose(), step.pose) + " short, counting it as there"
                                : aPressed && !drive.arrived() ? "skipped with A" : "";
                        if (!step.rollThrough || shortStop || aPressed) drive.holdHere();
                        aPressed = false;
                        if (step.job == Job.PICKUP) {
                            pickupStartGrabs = counter.grabsTotal();
                            phaseTimer.reset();
                            phase = Phase.WAITING_FOR_BALLS;
                        } else {
                            phase = Phase.DONE_HERE;
                        }
                    }
                    status = step.job == Job.PICKUP ? "creeping in with the intake on" : "driving, intake on";
                    break;
                }
                case PLOWING:
                    status = "folding the plow " + (step.job == Job.PLOW_DOWN ? "down" : "up");
                    if (plow.isSettled()) phase = Phase.DONE_HERE;
                    break;
                case WAITING_FOR_BALLS: {
                    int got = counter.grabsTotal() - pickupStartGrabs;
                    boolean timeUp = got == 0 ? phaseTimer.seconds() > PICKUP_WAIT_SEC
                            : counter.secSinceGrab() > PICKUP_MORE_SEC;
                    status = String.format(Locale.US, "picking up, %d in so far", got);
                    if (timeUp || counter.isFull() || aPressed) {
                        note = got == 0 ? "picked up nothing it could count (it still shoots, the count can miss)"
                                : "picked up " + got;
                        aPressed = false;
                        phase = Phase.DONE_HERE;
                    }
                    break;
                }
                case SPINNING_UP: {
                    // Shooter waits 2 s at speed before the gate may open (RobotSettings.GATE_OPEN_WAIT_SEC).
                    boolean ready = spinTimer.seconds() >= SPIN_UP_SEC && shooter.isReadyToFeed();
                    boolean tooLong = spinTimer.seconds() > SPIN_UP_MAX_SEC;
                    status = String.format(Locale.US, "spinning up the launcher (%.1f s)", spinTimer.seconds());
                    if (ready || tooLong) {
                        if (tooLong && !ready) {
                            note = String.format(Locale.US, "launcher only reached %.0f RPM, firing anyway", shooter.getLauncherRpm());
                            shooter.skipWarmUp();
                        }
                        phaseTimer.reset();
                        phase = Phase.AIMING;
                    }
                    break;
                }
                case AIMING: {
                    boolean aimed = !tracker.hasTarget() || turret.isSteadyOnTarget();
                    status = "aiming the turret";
                    if (aimed || phaseTimer.seconds() > AIM_WAIT_SEC) {
                        volleyStartShots = counter.shotsTotal();
                        counter.resetShotTimer();
                        phaseTimer.reset();
                        phase = Phase.FIRING;
                    }
                    break;
                }
                case FIRING: {
                    feeding = true;   // gate open, feeder full, intake on
                    int shot = counter.shotsTotal() - volleyStartShots;
                    status = String.format(Locale.US, "shooting, %d out so far", shot);
                    boolean done = (shot > 0 && counter.secSinceShot() > VOLLEY_DONE_SEC)
                            || (shot == 0 && phaseTimer.seconds() > NO_SHOT_GIVE_UP_SEC)
                            || phaseTimer.seconds() > VOLLEY_MAX_SEC || aPressed;
                    if (done) {
                        feeding = false;
                        note = String.format(Locale.US, "shot %d (counted from the launcher slowing)", shot);
                        counter.set(0);   // whatever was in there went out
                        aPressed = false;
                        phase = Phase.DONE_HERE;
                    }
                    break;
                }
                case DONE_HERE: {
                    // Pickups and shots wait for A in step mode; drives just keep going.
                    boolean stops = step.job != Job.DRIVE && step.job != Job.PLOW_DOWN && step.job != Job.PLOW_UP;
                    waitingForA = stops && stepMode;
                    status = waitingForA ? "done, press A for the next step" : "done";
                    if (!stops || !stepMode || aPressed) stepDone = true;
                    break;
                }
            }
            if (step.job == Job.SHOOT && phase != Phase.FIRING && phase != Phase.DONE_HERE) intakeOn = i > 0;  // preloads: launcher alone first

            // ---- mechanisms ----
            shooter.setTargetRpm(solver.update(tracker, turret, motion));
            shooter.setSpinning(launcherOn);
            shooter.setIntaking(intakeOn);
            shooter.setFeeding(feeding);
            shooter.update();
            counter.update(shooter);
            PoseStorage.save(follower.pose(), turret.getAngleDeg());

            if (stepDone) {
                if (step.job == Job.SHOOT && i + 1 < steps.length && steps[i + 1].job != Job.SHOOT) {
                    launcherOn = false;   // no need to keep it spinning on the way to a pickup
                }
                i++;
                started = false;
                if (i < steps.length && steps[i].job != Job.SHOOT) intakeOn = true;
            }

            telemetry.addData("Status", status);
            telemetry.addData("Step", "%d of %d: %s", Math.min(i + 1, steps.length), steps.length,
                    i < steps.length ? steps[i].name : "finished");
            if (!note.isEmpty()) telemetry.addData("Last step", note);
            if (phase == Phase.DRIVING) telemetry.addLine("A skips this step.");
            telemetry.addData("Time", "%.1f s", clock.seconds());
            telemetry.addLine();
            telemetry.addData("Balls", counter.describe());
            telemetry.addData("Shot", solver.describe());
            telemetry.addData("Launcher", "%s, %.0f of %.0f RPM", !launcherOn ? "off" : shooter.isAtSpeed() ? "at speed" : "spinning up",
                    shooter.getLauncherRpm(), shooter.getTargetRpm());
            telemetry.addData("Intake", feeding ? "on, feeding the launcher (gate open)" : intakeOn ? "on, holding balls (gate closed)" : "off");
            telemetry.addData("Turret", "%s at %.0f deg (+ is left), %.1f deg off%s", turret.getState(), turret.getAngleDeg(),
                    turret.getErrorDeg(), turret.atRangeLimit() ? ", at the end of its range" : "");
            if (turret.safetyStop() != null) telemetry.addLine("TURRET STOPPED FOR SAFETY: " + turret.safetyStop());
            if (turret.encoderNote() != null) telemetry.addLine(turret.encoderNote());
            telemetry.addData("Camera", tracker.hasTarget() ? "sees the hive" : "can't see the hive");
            telemetry.addData("Plow", plow.describe());
            telemetry.addLine();
            telemetry.addData("Robot", inches(follower.pose()));
            telemetry.addData("Path", drive.note());
            telemetry.update();
        }

        shooter.stop();
        turret.stop();
        while (opModeIsActive()) {   // hold at park
            follower.update();
            telemetry.addData("Finished", "%.1f s. Everything is off.", clock.seconds());
            telemetry.update();
        }
        follower.stop();
    }

    private static String inchesFrom(Pose p, Pose target) {
        return target == null ? "0 in" : String.format(Locale.US, "%.1f in", p.distance(target));
    }

        // ================= 7 CAMERA BALLS =================

    private void runCameraBalls() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(BallFinder.HIVE_PIPELINE);
        limelight.start();
        BallFinder finder = new BallFinder(hardwareMap, limelight);
        if (finder.isFixed()) finder.lookAtFloor();   // a fixed floor camera stays on the ball pipeline
        while (opModeInInit()) {
            telemetry.addLine("Camera balls. No motors. The robot counts as sitting at (0, 0) facing forward.");
            telemetry.addLine();
            telemetry.addData("Camera mount", finder.isFixed()
                    ? String.format(Locale.US, "fixed, looking down %.0f deg, %.1f in up, %.1f in forward, %.1f in left",
                        -BallFinder.FIXED_PITCH_DEG, BallFinder.FIXED_HEIGHT_IN, BallFinder.FIXED_FORWARD_IN, BallFinder.FIXED_LEFT_IN)
                    : "on the turret, tilt " + finder.tiltStatus());
            telemetry.addData("Sees the floor", finder.canSeeFloor() ? "yes" : "no, " + finder.describe());
            telemetry.addData("Camera plugged in", limelight.isConnected() ? "yes" : "NO");
            telemetry.addData("Ball pipeline", "%d (a color pipeline tuned to pollen)", BallFinder.BALL_PIPELINE);
            if (!finder.isFixed()) telemetry.addLine("Dpad up looks at the floor, dpad down looks at the hive.");
            telemetry.update();
        }
        while (opModeIsActive()) {
            if (!finder.isFixed()) {
                if (gamepad1.dpadUpWasPressed()) finder.lookAtFloor();
                if (gamepad1.dpadDownWasPressed()) finder.lookAtHive();
            }
            Pose ball = finder.update(new Pose(0, 0, 0), 0);
            if (ball != null) telemetry.addData("Ball", "%.1f in ahead, %.1f in left", ball.x(), ball.y());
            else telemetry.addData("Ball", "none");
            telemetry.addData("Camera", finder.describe());
            telemetry.addLine();
            telemetry.addData("Looking at", finder.isLookingAtFloor() ? "floor" : "hive");
            telemetry.addData("Camera plugged in", limelight.isConnected() ? "yes" : "NO");
            telemetry.addData("Pipeline", "%d (want %d)", finder.lastPipeline(),
                    finder.isLookingAtFloor() ? BallFinder.BALL_PIPELINE : BallFinder.HIVE_PIPELINE);
            telemetry.addData("Blobs", "%d seen, %d big enough", finder.rawBlobs(), finder.blobsSeen());
            telemetry.addData("Last blob", finder.rawBlob());
            telemetry.addLine();
            telemetry.addLine(finder.isFixed()
                    ? "Distance wrong? Fix FIXED_HEIGHT_IN or FIXED_PITCH_DEG. Left wrong? Fix FIXED_YAW_DEG."
                    : "Distance wrong? Fix CAMERA_HEIGHT_IN or PITCH_DOWN_DEG.");
            telemetry.update();
        }
        limelight.stop();
    }

    // ================= 8 CHASE POLLEN =================

    enum ChaseHow {
        TURN_THEN_DRIVE("Turn to face it, then drive forward"),
        DRIVE_AT_IT("Drive at it and turn on the way (faster)");
        final String label;
        ChaseHow(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    /** Where the robot center stops, measured from the ball. About half the robot length puts the bumper on it. */
    public static double CHASE_STOP_FROM_CENTER_IN = 9;
    public static double CHASE_POWER = 0.5;
    /** How many camera frames in a row must see the ball before it goes. Stops one-frame flickers. */
    public static int CHASE_FRAMES_TO_TRUST = 3;
    /** The turn counts as done once it's within this many degrees for CHASE_TURN_SETTLE_SEC. */
    public static double CHASE_TURN_TOL_DEG = 3, CHASE_TURN_SETTLE_SEC = 0.25;
    /** While driving, it moves the target if the camera puts the ball this far from where it thought. */
    public static double CHASE_RETARGET_IN = 3;
    /** It stops re-aiming this close to the ball, since the ball drops out of view under the bumper. */
    public static double CHASE_STOP_LOOKING_IN = 20;
    public static double CHASE_RETARGET_EVERY_SEC = 0.3;
    /** Pollen it already went to is ignored within this radius, so it doesn't chase the same one twice. */
    public static double CHASE_DONE_RADIUS_IN = 8;
    /** Pause after reaching a pollen before looking for the next one. */
    public static double CHASE_PAUSE_SEC = 0.5;
    /** Look this long while standing still before turning to look somewhere else. */
    public static double SCAN_LOOK_SEC = 0.6;
    /** Each look-around turn. A bit less than the camera's 54 deg width, so the views overlap. */
    public static double SCAN_STEP_DEG = 45;
    /** Only trust the camera once the robot has been still this long (turning blurs the picture). */
    public static double SCAN_STILL_SEC = 0.3;

    private enum ChaseStep { LOOKING, LOOKING_AROUND, TURNING, CHECKING, DRIVING, PAUSING, NOTHING_LEFT, STOPPED }

    private void runChasePollen(ChaseHow how, List<LynxModule> hubs) {
        Follower follower = makeFollower();
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();
        BallFinder finder = new BallFinder(hardwareMap, limelight);
        if (follower == null || !finder.canSeeFloor()) {
            while (opModeInInit()) {
                if (follower == null) telemetry.addLine("Pedro isn't set up (Constants.create() returned null).");
                if (!finder.canSeeFloor()) telemetry.addLine("The camera can't see the floor: " + finder.describe());
                telemetry.update();
            }
            limelight.stop();
            return;
        }
        AutoDrive drive = new AutoDrive(follower);
        drive.setMaxPower(CHASE_POWER);
        follower.setPose(new Pose(72, 72, 0));   // middle of the field, so nothing on the map is in the way
        finder.lookAtFloor();

        while (opModeInInit()) {
            telemetry.addLine("Chase pollen. The robot drives to pollen it sees, up to "
                    + (int) BallFinder.MAX_BALL_DISTANCE_IN + " in away, then looks for the next one.");
            telemetry.addLine("If it sees nothing it turns " + (int) SCAN_STEP_DEG + " deg at a time to look around.");
            telemetry.addData("Mode", how);
            telemetry.addLine();
            telemetry.addLine("Clear the space around the robot and press start.");
            telemetry.addLine("B stops it. A starts it again.");
            telemetry.addLine();
            telemetry.addData("Camera", finder.describe());
            finder.update(follower.pose(), 0);
            telemetry.update();
        }
        if (isStopRequested()) { limelight.stop(); return; }

        ChaseStep step = ChaseStep.LOOKING;
        String last = "looking for pollen";
        Pose ball = null;
        List<Pose> done = new java.util.ArrayList<>();
        int seenInARow = 0, chases = 0;
        double turnedDeg = 0, scanHeading = 0;
        ElapsedTime stepTimer = new ElapsedTime(), facingTimer = new ElapsedTime(),
                retargetTimer = new ElapsedTime(), stillTimer = new ElapsedTime();
        drive.holdHere();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();
            Pose here = follower.pose();
            finder.update(here, 0);
            Pose seen = finder.nearestSkipping(here, done, CHASE_DONE_RADIUS_IN);
            boolean still = follower.velocity().linSpeed() < SmartAuto.PRETEND_SETTLED_SPEED
                    && Math.abs(follower.velocity().omega) < 0.15;
            if (!still) stillTimer.reset();
            boolean steadyView = stillTimer.seconds() > SCAN_STILL_SEC;
            seenInARow = seen != null ? seenInARow + 1 : 0;

            if (gamepad1.bWasPressed() && step != ChaseStep.STOPPED) {
                drive.holdHere();
                step = ChaseStep.STOPPED;
                last = "stopped (B). Press A to start again.";
            }

            switch (step) {
                case LOOKING:
                    if (steadyView && seen != null && seenInARow >= CHASE_FRAMES_TO_TRUST) {
                        ball = seen;
                        turnedDeg = 0;
                        if (how == ChaseHow.TURN_THEN_DRIVE) {
                            follower.hold(new Pose(here.x(), here.y(), facing(here, ball)));
                            step = ChaseStep.TURNING;
                            facingTimer.reset();
                            last = String.format(Locale.US, "saw pollen %.0f in away, turning %.0f deg",
                                    here.distance(ball), turnNeededDeg(here, ball));
                        } else {
                            driveToBall(drive, here, ball);
                            step = ChaseStep.DRIVING;
                            retargetTimer.reset();
                            last = String.format(Locale.US, "saw pollen %.0f in away, driving to it", here.distance(ball));
                        }
                        stepTimer.reset();
                    } else if (steadyView && stepTimer.seconds() > SCAN_LOOK_SEC) {
                        if (turnedDeg >= 360 - 1) {
                            step = ChaseStep.NOTHING_LEFT;
                            last = "looked all the way around, no pollen. Press A to look again.";
                        } else {
                            scanHeading = here.heading() + Math.toRadians(SCAN_STEP_DEG);
                            follower.hold(new Pose(here.x(), here.y(), scanHeading));
                            turnedDeg += SCAN_STEP_DEG;
                            step = ChaseStep.LOOKING_AROUND;
                            last = String.format(Locale.US, "nothing here, turning to look (%.0f of 360 deg)", turnedDeg);
                        }
                        stepTimer.reset();
                    }
                    break;
                case LOOKING_AROUND:
                    if (Math.abs(Math.toDegrees(angleWrap(scanHeading - here.heading()))) < CHASE_TURN_TOL_DEG + 2
                            || stepTimer.seconds() > 2) {
                        step = ChaseStep.LOOKING;
                        stepTimer.reset();
                        seenInARow = 0;
                    }
                    break;
                case TURNING: {
                    double offDeg = Math.abs(turnNeededDeg(here, ball));
                    if (offDeg > CHASE_TURN_TOL_DEG) facingTimer.reset();
                    if (facingTimer.seconds() > CHASE_TURN_SETTLE_SEC) {
                        step = ChaseStep.CHECKING;
                        stepTimer.reset();
                        last = "facing it, looking again";
                    } else if (stepTimer.seconds() > 3) {
                        step = ChaseStep.CHECKING;
                        stepTimer.reset();
                        last = String.format(Locale.US, "turn stalled %.0f deg off, going anyway", offDeg);
                    }
                    break;
                }
                case CHECKING:
                    // The distance is most accurate with the ball straight ahead, so look once more.
                    if (seen != null && seen.distance(ball) < 12) ball = seen;
                    if (seen != null || stepTimer.seconds() > 0.5) {
                        last = seen == null
                                ? "lost it after the turn, driving to where it was"
                                : String.format(Locale.US, "pollen %.0f in ahead, driving forward", here.distance(ball));
                        driveToBall(drive, here, ball);
                        step = ChaseStep.DRIVING;
                        retargetTimer.reset();
                        stepTimer.reset();
                    }
                    break;
                case DRIVING:
                    // Only re-aim at the same ball (close to the target), never jump to a different one.
                    if (seen != null && here.distance(seen) > CHASE_STOP_LOOKING_IN
                            && seen.distance(ball) > CHASE_RETARGET_IN && seen.distance(ball) < 12
                            && retargetTimer.seconds() > CHASE_RETARGET_EVERY_SEC) {
                        ball = seen;
                        driveToBall(drive, here, ball);
                        retargetTimer.reset();
                        last = "pollen moved or was misjudged, re-aimed";
                    }
                    if (drive.isStuck() || drive.arrived()) {
                        boolean stuck = drive.isStuck();
                        drive.holdHere();
                        done.add(ball);   // skip this one from now on, even if it got pushed a little
                        if (!stuck) chases++;
                        last = stuck ? "stuck on the way, skipping that one"
                                : String.format(Locale.US, "got there in %.1f s (%d so far), looking for the next one",
                                    stepTimer.seconds(), chases);
                        step = ChaseStep.PAUSING;
                        stepTimer.reset();
                    }
                    break;
                case PAUSING:
                    if (stepTimer.seconds() > CHASE_PAUSE_SEC) {
                        step = ChaseStep.LOOKING;
                        ball = null;
                        turnedDeg = 0;
                        seenInARow = 0;
                        stepTimer.reset();
                    }
                    break;
                case NOTHING_LEFT:
                case STOPPED:
                    if (gamepad1.aWasPressed()) {
                        done.clear();   // new pollen may be where old ones were
                        step = ChaseStep.LOOKING;
                        ball = null;
                        turnedDeg = 0;
                        seenInARow = 0;
                        stepTimer.reset();
                        last = "looking for pollen";
                    }
                    break;
            }

            telemetry.addData("Status", last);
            telemetry.addData("Step", step);
            telemetry.addData("Pollen reached", chases);
            if (ball != null) {
                telemetry.addData("Going to", "%.1f in away, %.0f deg to turn", here.distance(ball), turnNeededDeg(here, ball));
            }
            int fresh = countNew(finder.balls(), done);
            telemetry.addData("Camera sees", "%d new pollen, %d already reached", fresh, finder.balls().size() - fresh);
            telemetry.addLine();
            telemetry.addData("Camera", finder.describe());
            telemetry.addData("Robot", inches(here));
            telemetry.addData("Mode", how);
            telemetry.update();
        }
        follower.stop();
        limelight.stop();
    }

    /** How many of these balls are not near any spot in 'done'. */
    private static int countNew(List<Pose> balls, List<Pose> done) {
        int n = 0;
        for (Pose b : balls) {
            boolean old = false;
            for (Pose d : done) if (d.distance(b) < CHASE_DONE_RADIUS_IN) { old = true; break; }
            if (!old) n++;
        }
        return n;
    }

    private static double facing(Pose from, Pose to) {
        return Math.atan2(to.y() - from.y(), to.x() - from.x());
    }

    /** Degrees the robot still has to turn to face the ball (+ = left). */
    private static double turnNeededDeg(Pose here, Pose ball) {
        return Math.toDegrees(angleWrap(facing(here, ball) - here.heading()));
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

    // ================= 2, 4, 5 DRIVE TESTS =================

    /** Blocked recovery gives up and waits for A after this many stucks on one leg. */
    public static int MAX_STUCK_PER_LEG = 3;

    private void runDriveTest(Test test, int distance, List<LynxModule> hubs) {
        Follower follower = makeFollower();
        if (follower == null) { waitWithPedroMissing(); return; }
        AutoDrive drive = new AutoDrive(follower);
        Pose a = new Pose(72, 72, 0);   // middle of the field, so nothing on the map is in the way
        Pose b = new Pose(72 + distance, 72, 0);
        follower.setPose(a);
        if (test == Test.AVOID_OBSTACLE) drive.addObstacle(new CircleZone(new Point(72 + distance / 2.0, 72), 5));
        drive.setMaxPower(test == Test.BLOCKED_RECOVERY ? 0.4 : 1.0);

        while (opModeInInit()) {
            telemetry.addLine(String.valueOf(test));
            if (test == Test.AVOID_OBSTACLE) {
                telemetry.addLine("Drives " + distance + " in forward and back around a pretend 10 in circle in the middle.");
            } else if (test == Test.BLOCKED_RECOVERY) {
                telemetry.addLine("Drives forward slowly. Block it with a box: it should back off and go around.");
                telemetry.addLine("After " + MAX_STUCK_PER_LEG + " blocks in a row it stops. Press A to try again.");
            } else {
                telemetry.addLine("Drives " + distance + " in forward, then back, over and over. Watch how far off each stop is.");
            }
            telemetry.addLine("Clear " + (distance + 12) + " in in front of the robot.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        boolean forward = true;
        drive.goTo(b);
        int legs = 0, stucks = 0, stuckThisLeg = 0;
        boolean backingOff = false, gaveUp = false;
        String last = "driving";
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            drive.update();

            if (gaveUp) {
                if (gamepad1.aWasPressed()) {
                    gaveUp = false;
                    stuckThisLeg = 0;
                    drive.goTo(forward ? b : a);
                    last = "trying again";
                }
            } else if (backingOff) {
                // Finish backing off before planning a new path.
                if (drive.arrived() && follower.velocity().linSpeed() < SmartAuto.PRETEND_SETTLED_SPEED) {
                    backingOff = false;
                    drive.goTo(forward ? b : a);
                    last += drive.lastUsedWeaver() ? ", going around it" : ", trying the same way";
                }
            } else if (test == Test.BLOCKED_RECOVERY && drive.isStuck()) {
                stucks++;
                stuckThisLeg++;
                if (stuckThisLeg > MAX_STUCK_PER_LEG) {
                    drive.holdHere();
                    gaveUp = true;
                    last = "blocked " + stuckThisLeg + " times, gave up. Clear the way and press A.";
                } else {
                    boolean marked = drive.markBlockedAhead();
                    drive.backOff(SmartAuto.BACK_OFF_IN);
                    backingOff = true;
                    last = "blocked (" + stucks + " total), backing off"
                            + (marked ? "" : ". The block is at the end spot, so it can't go around");
                }
            } else if (drive.arrived() && !drive.isDriving()) {
                stuckThisLeg = 0;
                Pose p = follower.pose(), t = forward ? b : a;
                last = String.format(Locale.US, "stop %d was off by %.2f in, %.1f deg", ++legs,
                        p.distance(t), Math.toDegrees(p.heading() - t.heading()));
                forward = !forward;
                drive.goTo(forward ? b : a);
            }

            String doing = gaveUp ? "gave up, press A" : backingOff ? "backing off" : drive.isStuck() ? "stuck"
                    : forward ? "driving forward" : "driving back";
            telemetry.addData("Status", doing);
            telemetry.addData("Last", last);
            telemetry.addLine();
            if (test == Test.BLOCKED_RECOVERY) telemetry.addData("Distance left", "%.1f in", drive.distanceToTarget());
            telemetry.addData("Path", drive.lastUsedWeaver() ? "curving around obstacles" : "straight line");
            telemetry.addData("Obstacles", drive.obstacles().size());
            telemetry.addData("Speed", "%.1f in/s (average %.0f)", follower.velocity().linSpeed(), drive.learnedAvgSpeed());
            telemetry.addData("Robot", inches(follower.pose()));
            if (!drive.note().isEmpty()) telemetry.addData("Note", drive.note());
            telemetry.update();
        }
        follower.stop();
    }

    // ================= 6 BALL COUNTING =================

    private void runBallCounter(List<LynxModule> hubs) {
        Shooter shooter = new Shooter(hardwareMap);
        BallCounter counter = new BallCounter();
        while (opModeInInit()) {
            telemetry.addLine("Ball counting. No driving.");
            telemetry.addLine("RB: intake on/off.  LT: launcher on/off.  Hold RT: feed (shoot).");
            telemetry.addLine("Dpad up resets the count to " + BallCounter.PRELOADS + ". Each shot should add one.");
            telemetry.update();
        }
        double minRpm = 0;
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (gamepad1.rightBumperWasPressed()) shooter.setIntaking(!shooter.isIntaking());
            if (gamepad1.leftTriggerWasPressed()) shooter.setSpinning(!shooter.isSpinning());
            if (gamepad1.dpadUpWasPressed()) counter.set(BallCounter.PRELOADS);
            shooter.setTargetRpm(2250);   // was 2450
            shooter.setFeeding(gamepad1.right_trigger > 0.5);
            shooter.update();
            counter.update(shooter);

            double rpm = shooter.getLauncherRpm();
            if (!shooter.isFeeding()) minRpm = rpm; else minRpm = Math.min(minRpm, rpm);
            telemetry.addData("Count", counter.describe());
            telemetry.addLine();
            telemetry.addData("Launcher", "%.0f of %.0f RPM", rpm, shooter.getTargetRpm());
            telemetry.addData("Lowest while feeding", "%.0f RPM (dropped %.0f)", minRpm, shooter.getTargetRpm() - minRpm);
            telemetry.addData("Counts a shot at a drop of", "%.0f RPM (SHOT_DIP_RPM)", BallCounter.SHOT_DIP_RPM);
            telemetry.addLine();
            telemetry.addData("Intake", "%.2f A (normal %.2f A), %.0f RPM", shooter.isIntaking() ? shooter.getIntakeAmps() : 0,
                    counter.ampsBase(), shooter.getIntakeRpm());
            telemetry.addData("Counts a grab at", "%.2f A over normal (GRAB_AMPS_ABOVE_BASE)", BallCounter.GRAB_AMPS_ABOVE_BASE);
            shooter.addTelemetry(telemetry);
            telemetry.update();
        }
        shooter.stop();
    }

    // ================= 1 FIELD POSITION =================

    private void runFieldPosition(Alliance alliance, List<LynxModule> hubs) {
        Follower f = makeFollower();
        com.pedropathing.localization.Localizer pinpoint = f == null ? null : f.localizer;
        FieldMap map = new FieldMap(alliance);
        AutoSettings.StartSpot start = AutoSettings.StartSpot.AUDIENCE_WALL;
        Zone audienceHalf = map.partnerZone(AutoSettings.PartnerSide.AUDIENCE_HALF);
        Zone farHalf = map.partnerZone(AutoSettings.PartnerSide.FAR_HALF);
        Zone hive = map.hiveZone();

        while (opModeInInit()) {
            if (pinpoint == null) telemetry.addLine("Pedro isn't set up (Constants.create() returned null).");
            telemetry.addLine("Put the robot on the " + alliance + " audience-wall start spot and press start.");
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
            double secToParkA = p.distance(parkA) * 1.15 / avgSpeed + AutoDrive.SETTLE_SEC + 2;
            double secLeft = Math.max(0, SmartAuto.AUTO_LENGTH_SEC - clock.seconds());

            telemetry.addData("Robot", inches(p));
            telemetry.addData("Time left", "%.1f s", secLeft);
            if (secLeft <= secToParkA) telemetry.addLine("SmartAuto would leave to park now.");
            telemetry.addLine();
            telemetry.addData("Park A", "%.0f in, %.1f s away", p.distance(parkA), secToParkA);
            telemetry.addData("Park B", "%.0f in", p.distance(parkB));
            telemetry.addData("Audience half", robot.isInside(audienceHalf) ? "inside" : "-");
            telemetry.addData("Far half", robot.isInside(farHalf) ? "inside" : "-");
            telemetry.addData("Hive keep-out", robot.isInside(hive) ? "TOUCHING" : "-");
            telemetry.addLine();
            for (AutoSettings.Flower flower : AutoSettings.Flower.values()) {
                telemetry.addData(flower.toString(), "%.0f in", center.distanceTo(new Point(map.flower(flower).x(), map.flower(flower).y())));
            }
            telemetry.update();
        }
    }
}
