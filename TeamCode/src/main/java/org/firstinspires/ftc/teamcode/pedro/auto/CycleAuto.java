package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.prompts.ValuePrompt;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.Flower;
import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.StartSpot;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * A fixed route, the same every match, copied from team 21229's 248-point practice match video:
 * shoot the preloads from the start spot, sweep the garden, drive to the other side and shoot,
 * pick up at the scoring side flower, shoot, pick up at the alliance wall flower, shoot, then go
 * round the flowers again while time allows and park in the loading zone. From the far wall it
 * does the flowers first and the garden last.
 *
 * Red or blue: pick it in the menu, or press X (blue) or B (red) on gamepad 1 after the menu.
 *
 * It doesn't plan like SmartAuto. The route is fixed. These run on top of it:
 * - The turret works like drive's: camera first, and when it loses the tags it keeps pointing at
 *   the hive for 2 s. Driving to a pickup or to park with no tags it faces forward and locks. On
 *   the way to a shooting spot it aims at the hive by odometry until the camera finds the tags.
 *   It never goes past its limits (60 left / 60 right in Turret).
 * - Robot light (goBILDA "light"): green launcher up to speed, teal camera locked on the tags.
 * - Launcher speed comes from the distance (ShotSolver), corrected for driving toward the hive.
 * - The launcher never stops, so shots don't wait for it to spin up.
 * - Shooting on the move: on the way to a shooting spot it fires as soon as it's close, the
 *   launcher is ready and the turret is locked on, without stopping first.
 * - A volley ends 1 s after the last ball goes out, right away once 4 are counted, or 1.5 s with none.
 * - Park timer: before each step it checks the step still leaves time to park. If not, it shoots
 *   whatever it's holding from where it is (if there's time) and parks. It also leaves for park
 *   in the middle of a step if time runs short.
 * - Stuck or pushed short: it counts the spot as reached and carries on instead of stalling.
 * - Teleop (drive) starts with this auto's pose, turret angle and alliance.
 * - Writes cycle_auto_log.txt with the time of every step, to compare against the video.
 * - "Partner shoots first" in the menu: it holds the preloads with the launcher spinning and the
 *   turret aimed until the partner's time is up and the hive has sat still for HIVE_STILL_SEC,
 *   then shoots at whichever cell is up (the camera reads it, however the hive started).
 *
 * Spots are red-side numbers; blue is worked out from them. Shooting spots only need x and y,
 * the robot turns to face the hive on its own.
 */
@Autonomous(name = "CycleAuto", group = "auto", preselectTeleOp = "drive")
public class CycleAuto extends LinearOpMode {

    // ---------- route (red side, inches) ----------
    /** Where it shoots after the garden: across on the other side of our half, facing the hive.
     *  Was {30, 112}: moved 6 in back from the hive and 3 in toward the blue side after testing. */
    public static double[] SHOOT_AFTER_GARDEN = {30.7, 117.5};
    /** Where it shoots after the alliance wall flower: backed out from the wall, facing the hive. */
    public static double[] SHOOT_AFTER_WALL_FLOWER = {20, 36};
    /** Where it shoots after the scoring side flower. */
    public static double[] SHOOT_AFTER_FAR_FLOWER = {30.7, 117.5};   // same spot as after the garden
    /** Extra rounds of both flowers after the first, if time allows (the park timer cuts it short). */
    public static int EXTRA_ROUNDS = 2;
    /** Garden: turn to face the wall here, out from it, then creep straight in to GARDEN_PICKUP.
     *  It used to turn right at the wall and was too close. x lines the intake up with the outer ball. */
    public static double[] GARDEN_TURN = {9.8, 28, 270};
    public static double[] GARDEN_PICKUP = {9.8, 9.5, 270};
    /** Tilt the camera this many degrees lower than in drive while looking at the hive. */
    public static double CAMERA_DOWN_DEG = 5;

    // ---------- speed and timing ----------
    public static double AUTO_LENGTH_SEC = 30;
    public static double DRIVE_POWER = 1.0;   // full speed
    /** Speed creeping into a flower with the intake on. */
    public static double INTAKE_POWER = 0.35;
    /** Give up creeping in after this long and pick up from where it is. */
    public static double CREEP_MAX_SEC = 2.0;
    /** Time in the flower with the intake on. */
    public static double PICKUP_DWELL_SEC = 1.5;
    /** Leave the flower early when the ball counter says 4 are in. The grab count isn't tuned yet. */
    public static boolean TRUST_GRAB_COUNT = false;

    /** Start shooting this close to the shooting spot, while still driving. 0 turns it off. */
    public static double SHOOT_EARLY_IN = 12;
    /** At the spot, wait this long for a camera lock before firing on the odometry aim. */
    public static double AIM_WAIT_SEC = 1.0;
    /** Fire anyway if the launcher isn't ready after this long. */
    public static double SPIN_UP_MAX_SEC = 4.0;
    public static double VOLLEY_DONE_SEC = 1.0;
    public static double NO_SHOT_SEC = 1.5;
    public static double VOLLEY_MAX_SEC = 4.0;
    /** Every volley after the first: keep the gate closed this much longer before feeding. */
    public static double LATER_VOLLEY_GATE_WAIT_SEC = 0.5;
    /** End the volley the moment 4 shots are counted. */
    public static boolean END_AT_FOUR_SHOTS = true;

    /** Partner shoots first: after their time is up, wait for the hive to sit still this long
     *  (camera sees which cell is up and nothing is moving) before shooting the preloads. */
    public static double HIVE_STILL_SEC = 0.75;
    /** Partner shoots first: shoot anyway this long after their time, even if the hive never looked still. */
    public static double PARTNER_MAX_EXTRA_SEC = 4.0;

    /** Time a volley usually takes, for the park timer. */
    public static double SHOOT_EST_SEC = 2.0;
    /** Spare time the park timer keeps. */
    public static double PARK_MARGIN_SEC = 1.0;

    // ---------- menu ----------
    enum Plan {
        EVERYTHING("Garden, both flowers, then round again while time allows"),
        ONCE("Garden and both flowers once"),
        GARDEN("Preloads and the garden"),
        PRELOADS("Preloads only, then park");
        final String label;
        Plan(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    enum FirstShot {
        US("We shoot our preloads right away"),
        PARTNER("Partner shoots first, we wait for them");
        final String label;
        FirstShot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    private enum Job { SHOOT, PICKUP, PARK }
    private enum Phase { DRIVE, CREEP, DWELL, WAIT_PARTNER, AIM, FIRE, PARKED }

    private static class Step {
        final String name; final Job job; final Flower flower; final Pose spot;
        Step(String n, Job j, Flower f, Pose s) { name = n; job = j; flower = f; spot = s; }
    }

    // ---------- robot ----------
    private Follower follower;
    private AutoDrive drive;
    private FieldMap map;
    private Shooter shooter;
    private BallCounter counter;
    private HiveTracker tracker;
    private Turret turret;
    private RobotMotion motion;
    private ShotSolver solver;
    private IndicatorLight light;

    // ---------- run state ----------
    private Alliance alliance = Alliance.RED;
    private StartSpot start = StartSpot.AUDIENCE_WALL;
    private Plan plan = Plan.EVERYTHING;
    private boolean partnerFirst = false;
    private double partnerSec = 0;
    private Pose startPose;
    private final List<Step> route = new ArrayList<>();
    private int index = 0;
    private Phase phase = Phase.DRIVE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();   // how long the hive has looked still
    private boolean firing = false, intakeOn = false, loaded = true, firedOnTheMove = false;
    private int volleyStartShots = 0, pickupStartGrabs = 0, scored = 0, volleys = 0;
    private double gateWait = 0;   // this volley's extra gate wait
    private String lastNote = "", parkReason = "";
    private final List<String> log = new ArrayList<>();

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Prompter prompter = new Prompter(this);
        prompter.prompt("alliance", new OptionPrompt<>("Alliance", Alliance.RED, Alliance.BLUE))
                .prompt("start", new OptionPrompt<>("Start spot", StartSpot.class))
                .prompt("plan", new OptionPrompt<>("How much to do", Plan.class))
                .prompt("delay", new ValuePrompt<>("Wait at the start (s)", Integer.class, 0, 15, 0, 1))
                .prompt("first", new OptionPrompt<>("Who shoots first", FirstShot.class))
                .prompt("partnerSec", () -> prompter.getOrDefault("first", FirstShot.US) == FirstShot.PARTNER
                        ? new ValuePrompt<>("How long the partner takes to shoot (s)", Integer.class, 1, 20, 5, 1)
                        : null)
                .showSummary();
        while (opModeInInit() && !prompter.isCompleted()) prompter.run();
        alliance = prompter.getOrDefault("alliance", Alliance.RED);
        start = prompter.getOrDefault("start", StartSpot.AUDIENCE_WALL);
        plan = prompter.getOrDefault("plan", Plan.EVERYTHING);
        int delaySec = prompter.getOrDefault("delay", 0);
        partnerFirst = prompter.getOrDefault("first", FirstShot.US) == FirstShot.PARTNER;
        partnerSec = partnerFirst ? prompter.getOrDefault("partnerSec", 5) : 0;
        // The menu buttons count as presses too. Clear them, or a B from the menu switches to red below.
        for (com.qualcomm.robotcore.hardware.Gamepad g : new com.qualcomm.robotcore.hardware.Gamepad[]{gamepad1, gamepad2}) {
            g.xWasPressed(); g.bWasPressed(); g.aWasPressed(); g.yWasPressed();
        }

        try { follower = Constants.create(hardwareMap); } catch (Exception e) { follower = null; }
        if (follower == null) {
            while (opModeInInit()) {
                telemetry.addLine("Pedro isn't set up (Constants.create() returned null). Can't run this auto.");
                telemetry.update();
            }
            return;
        }
        shooter = new Shooter(hardwareMap);
        counter = new BallCounter();
        tracker = new HiveTracker(hardwareMap, alliance);
        BallFinder finder = new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags
        finder.setHiveTiltDownDeg(CAMERA_DOWN_DEG);                                // ...5 deg lower than drive
        tracker.setCameraPitchDeg(HiveTracker.CAMERA_PITCH_DEG - CAMERA_DOWN_DEG);  // so heights and distance stay right
        turret = new Turret(hardwareMap, "axon");
        light = new IndicatorLight(hardwareMap, "light");
        motion = new RobotMotion(hardwareMap, follower);
        solver = new ShotSolver(new ShotTable());
        setUp(alliance);

        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (gamepad1.xWasPressed() && alliance != Alliance.BLUE) setUp(Alliance.BLUE);
            if (gamepad1.bWasPressed() && alliance != Alliance.RED) setUp(Alliance.RED);
            double estimate = estimateRouteSec(startPose) + delaySec;
            follower.update();
            tracker.update();
            telemetry.addLine("CycleAuto is ready. Point the turret straight forward, load 4.");
            telemetry.addData("Alliance", "%s (X blue, B red)", alliance);
            telemetry.addData("Plan", "%s, %s", start == StartSpot.AUDIENCE_WALL ? "audience wall" : "far wall", plan);
            if (partnerFirst) telemetry.addData("Partner first", "waits %.0f s, then for the hive to sit still", partnerSec);
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED, aiming by odometry only"
                    : tracker.hasTarget() ? "sees our hive"
                    : tracker.seesOtherHive() ? "sees the OTHER alliance's hive. Wrong alliance? X blue, B red"
                    : "can't see our hive");
            if (!light.isConnected()) telemetry.addLine("No \"light\" servo in the config, so the light is off.");
            telemetry.addData("Camera tilt", finder.hasTilt()
                    ? String.format(Locale.US, "%.0f deg up (%.0f lower than drive)", tracker.getCameraPitchDeg(), CAMERA_DOWN_DEG)
                    : "can't tilt: " + finder.tiltStatus());
            telemetry.addData("Turret", turret.hasEncoder() ? "servo set up" : "NOT SET UP, run TurretServoTune. It stays still");
            telemetry.addData("Route", "%d steps, about %.0f s if nothing goes wrong (the park timer trims it)",
                    route.size(), estimate);
            for (int n = 0; n < route.size() && n < 12; n++) telemetry.addLine((n + 1) + ". " + route.get(n).name);
            telemetry.update();
        }
        if (isStopRequested()) return;

        follower.setPose(startPose);
        clock.reset();
        shooter.setSpinning(true);   // spins the whole auto, so it's ready at every shooting spot
        note("start" + (delaySec > 0 ? ", waiting " + delaySec + " s" : ""));
        while (opModeIsActive() && clock.seconds() < delaySec) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            senseAndAct();
            telemetry.addData("Waiting", "%.1f s", delaySec - clock.seconds());
            telemetry.update();
        }
        startStep();

        ElapsedTime telemetryTimer = new ElapsedTime();
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (phase != Phase.PARKED && current().job != Job.PARK && mustParkNow()) {
                parkReason = String.format(Locale.US, "%.1f s left, parking takes %.1f s", timeLeft(), parkCost(follower.pose()));
                jumpToPark();
            }
            runStep();
            senseAndAct();
            if (telemetryTimer.milliseconds() > 100) { telemetryTimer.reset(); showTelemetry(); }
        }

        PoseStorage.save(follower.pose(), turret.getAngleDeg());
        turret.stop();
        shooter.stop();
        light.off();
        saveLog();
    }

    // ================= route =================

    /** Field, drive, camera, turret and route for one alliance. Called again if X or B changes it in INIT. */
    private void setUp(Alliance a) {
        alliance = a;
        PoseStorage.alliance = a;   // drive starts on the same alliance
        map = new FieldMap(a);
        drive = new AutoDrive(follower);
        drive.addObstacle(map.frameZone());
        drive.setMaxPower(DRIVE_POWER);
        tracker.setAlliance(a);
        double[] hive = map.hiveCenter();
        turret.setHiveFieldPosition(hive[0], hive[1]);
        startPose = map.start(start);
        follower.setPose(startPose);
        buildRoute();
    }

    private void buildRoute() {
        route.clear();
        route.add(new Step("shoot the preloads", Job.SHOOT, null, null));
        // Blue is red turned 180 degrees, so blue's far wall is red's audience wall (garden first).
        if (map.redEquivalent(start) == StartSpot.FAR_WALL) {
            // From the far wall the flowers are close and the garden is across the field.
            if (plan == Plan.ONCE || plan == Plan.EVERYTHING) { addTrip(Flower.SCORING_SIDE); addTrip(Flower.ALLIANCE_WALL); }
            if (plan != Plan.PRELOADS) addTrip(Flower.GARDEN);
        } else {
            if (plan != Plan.PRELOADS) addTrip(Flower.GARDEN);
            if (plan == Plan.ONCE || plan == Plan.EVERYTHING) { addTrip(Flower.SCORING_SIDE); addTrip(Flower.ALLIANCE_WALL); }
        }
        if (plan == Plan.EVERYTHING) {
            for (int k = 0; k < EXTRA_ROUNDS; k++) { addTrip(Flower.SCORING_SIDE); addTrip(Flower.ALLIANCE_WALL); }
        }
        route.add(new Step("park", Job.PARK, null, null));
    }

    private void addTrip(Flower f) {
        String name = f == Flower.GARDEN ? "garden" : f == Flower.ALLIANCE_WALL ? "wall flower" : "far flower";
        route.add(new Step("pick up at the " + name, Job.PICKUP, f, pickupSpot(f)));
        route.add(new Step("shoot after the " + name, Job.SHOOT, null, shootSpotAfter(f)));
    }

    /** Where the intake ends up at a pickup. */
    private Pose pickupSpot(Flower f) {
        return f == Flower.GARDEN ? map.pose(GARDEN_PICKUP) : map.flower(f);
    }

    /** Where it turns to face a pickup before creeping in. */
    private Pose approachFor(Flower f) {
        return f == Flower.GARDEN ? map.pose(GARDEN_TURN) : map.flowerApproach(f);
    }

    /** A shooting spot turned to face the hive. */
    private Pose shootSpotAfter(Flower f) {
        double[] xy = f == Flower.GARDEN ? SHOOT_AFTER_GARDEN
                : f == Flower.ALLIANCE_WALL ? SHOOT_AFTER_WALL_FLOWER : SHOOT_AFTER_FAR_FLOWER;
        double hx = FieldMap.HIVE_FACE_X, hy = (FieldMap.AUDIENCE_CELL[1] + FieldMap.FAR_CELL[1]) / 2;
        double deg = Math.toDegrees(Math.atan2(hy - xy[1], hx - xy[0]));
        return map.pose(new double[]{xy[0], xy[1], deg});
    }

    private Pose parkFrom(Pose p) {
        Pose a = map.park(AutoSettings.ParkSpot.A), b = map.park(AutoSettings.ParkSpot.B);
        return p.distance(a) <= p.distance(b) ? a : b;
    }

    private Step current() { return route.get(Math.min(index, route.size() - 1)); }

    /** The next shooting spot after step i, or null. */
    private Pose nextShootSpot(int i) {
        for (int k = i + 1; k < route.size(); k++) {
            Step s = route.get(k);
            if (s.job == Job.SHOOT) return s.spot;
            if (s.job == Job.PARK) return null;
        }
        return null;
    }

    // ================= park timer =================

    private double timeLeft() { return AUTO_LENGTH_SEC - clock.seconds(); }

    private double parkCost(Pose from) { return drive.estimateSec(from, parkFrom(from)); }

    private boolean mustParkNow() { return timeLeft() < parkCost(follower.pose()) + PARK_MARGIN_SEC; }


    private double stepCost(int i, Pose from) {
        Step s = route.get(i);
        if (s.job == Job.SHOOT) {
            Pose spot = s.spot == null ? from : s.spot;
            return drive.estimateSec(from, spot) + partnerWait(i) + SHOOT_EST_SEC + parkCost(spot);
        }
        if (s.job == Job.PICKUP) {
            Pose approach = approachFor(s.flower), in = s.spot;
            double t = drive.estimateSec(from, approach) + drive.estimateSec(approach, in) + PICKUP_DWELL_SEC;
            Pose shot = nextShootSpot(i);
            return shot == null ? t + parkCost(in) : t + drive.estimateSec(in, shot) + SHOOT_EST_SEC + parkCost(shot);
        }
        return parkCost(from);
    }


    /** Partner shoots first: the wait before our preloads (only the first step, before any volley). */
    private double partnerWait(int i) {
        return partnerFirst && i == 0 && volleys == 0 ? Math.max(0, partnerSec - clock.seconds()) + HIVE_STILL_SEC : 0;
    }

    private double estimateRouteSec(Pose from) {
        double t = partnerFirst ? partnerSec + HIVE_STILL_SEC : 0;
        for (Step s : route) {
            if (s.job == Job.SHOOT) {
                if (s.spot != null) { t += drive.estimateSec(from, s.spot); from = s.spot; }
                t += SHOOT_EST_SEC;
            } else if (s.job == Job.PICKUP) {
                Pose approach = approachFor(s.flower);
                t += drive.estimateSec(from, approach) + drive.estimateSec(approach, s.spot) + PICKUP_DWELL_SEC;
                from = s.spot;
            } else {
                t += parkCost(from);
            }
        }
        return t;
    }

    private void jumpToPark() {
        note("leaving for park: " + parkReason);
        index = route.size() - 1;
        firing = false;
        startStep();
    }

    // ================= steps =================

    private void startStep() {
        Step s = current();
        Pose here = follower.pose();
        // Skip a shot with nothing to shoot, and anything that would leave no time to park.
        while (s.job != Job.PARK) {
            if (s.job == Job.SHOOT && !loaded) { index++; s = current(); continue; }
            double need = stepCost(index, here) + PARK_MARGIN_SEC;
            if (need <= timeLeft()) break;
            note(String.format(Locale.US, "skipping '%s' (needs %.1f s, %.1f left)", s.name, need, timeLeft()));
            boolean shootHere = loaded && SHOOT_EST_SEC + parkCost(here) + PARK_MARGIN_SEC <= timeLeft();
            index = route.size() - 1;
            if (shootHere) {
                route.add(index, new Step("shoot from here before parking", Job.SHOOT, null, null));
            }
            parkReason = "out of time for the next step";
            s = current();
        }

        phaseTimer.reset();
        firedOnTheMove = false;
        // Shooting
        // tags for a while means face forward and lock, like drive.
        turret.setForwardWhenLost(s.job != Job.SHOOT);
        switch (s.job) {
            case SHOOT:
                if (s.spot == null) {
                    drive.holdHere();
                    if (partnerFirst && index == 0 && volleys == 0) {
                        note("waiting for the partner to shoot");
                        stillTimer.reset();
                        phase = Phase.WAIT_PARTNER;
                    } else {
                        phase = Phase.AIM;
                    }
                } else {
                    drive.goTo(s.spot, DRIVE_POWER, false);
                    phase = Phase.DRIVE;
                }
                break;
            case PICKUP:
                intakeOn = true;

                // flower
                drive.goTo(approachFor(s.flower), DRIVE_POWER, s.flower != Flower.GARDEN);
                phase = Phase.DRIVE;
                break;
            case PARK:
                intakeOn = false;
                drive.goTo(parkFrom(here), DRIVE_POWER, false);
                phase = Phase.DRIVE;
                break;
        }
    }

    private void nextStep() {
        index++;
        if (index >= route.size()) { phase = Phase.PARKED; return; }
        startStep();
    }

    private boolean aimOk() {
        return tracker.hasTarget() && tracker.isShotAllowed() && turret.isSteadyOnTarget() && !turret.atRangeLimit();
    }

    private void startVolley(String how) {
        firing = true;
        gateWait = volleys > 0 ? LATER_VOLLEY_GATE_WAIT_SEC : 0;
        volleys++;
        intakeOn = true;
        volleyStartShots = counter.shotsTotal();
        counter.resetShotTimer();
        phaseTimer.reset();
        phase = Phase.FIRE;
        note("firing" + how + ", " + solver.describe());
    }

    private void runStep() {
        Step s = current();
        boolean stuck = drive.isStuck() || drive.stoppedShort();
        switch (phase) {
            case DRIVE: {
                boolean there = drive.arrived() || stuck;
                if (s.job == Job.SHOOT) {
                    // Shoot on the move: close, ready and locked on, so don't wait to stop.
                    boolean close = drive.distanceToTarget() <= SHOOT_EARLY_IN;
                    if (!there && close && shooter.isReadyToFeed() && aimOk()) {
                        firedOnTheMove = true;
                        startVolley(String.format(Locale.US, " on the move, %.0f in out", drive.distanceToTarget()));
                    } else if (there) {
                        if (stuck) note("stopped " + inches(drive.distanceToTarget()) + " short of the shooting spot, shooting from here");
                        phaseTimer.reset();
                        phase = Phase.AIM;
                    }
                } else if (s.job == Job.PICKUP && there) {
                    if (stuck) note("stopped short of the flower, creeping in from here");
                    drive.goTo(s.spot, INTAKE_POWER, false);
                    phaseTimer.reset();
                    phase = Phase.CREEP;
                } else if (s.job == Job.PARK && there) {
                    drive.holdHere();
                    note("parked" + (parkReason.isEmpty() ? "" : " (" + parkReason + ")"));
                    phase = Phase.PARKED;
                }
                break;
            }
            case CREEP:
                if (drive.arrived() || stuck || phaseTimer.seconds() > CREEP_MAX_SEC) {
                    drive.holdHere();
                    pickupStartGrabs = counter.grabsTotal();
                    phaseTimer.reset();
                    phase = Phase.DWELL;
                }
                break;
            case DWELL: {
                int got = counter.grabsTotal() - pickupStartGrabs;
                if (phaseTimer.seconds() > PICKUP_DWELL_SEC || (TRUST_GRAB_COUNT && counter.isFull())) {
                    loaded = true;   // shoot after every pickup, the grab count can miss
                    note(s.name + ": counted " + got + " in");
                    nextStep();
                }
                break;
            }
            case WAIT_PARTNER: {
                // Launcher spins and the turret aims the whole time. The partner's balls may tip the
                // hive, so wait for it to sit still, then the normal aim picks whichever cell is up.
                if (!hiveLooksStill()) stillTimer.reset();
                double t = clock.seconds();
                boolean still = !tracker.isConnected() || stillTimer.seconds() >= HIVE_STILL_SEC;
                if (t >= partnerSec && still) {
                    note(String.format(Locale.US, "partner done, hive still, %s up", tracker.getUpCell() == null ? "unknown cell" : tracker.getUpCell().toString().toLowerCase(Locale.US)));
                    phaseTimer.reset();
                    phase = Phase.AIM;
                } else if (t >= partnerSec + PARTNER_MAX_EXTRA_SEC) {
                    note("hive never looked still after the partner, shooting anyway");
                    phaseTimer.reset();
                    phase = Phase.AIM;
                }
                break;
            }
            case AIM: {
                boolean ready = shooter.isReadyToFeed();
                if (!ready && clock.seconds() > SPIN_UP_MAX_SEC && phaseTimer.seconds() > 0.5) {
                    shooter.skipWarmUp();
                    note(String.format(Locale.US, "launcher only at %.0f of %.0f RPM, firing anyway",
                            shooter.getLauncherRpm(), shooter.getTargetRpm()));
                    ready = true;
                }
                if (ready && aimOk()) startVolley("");
                else if (ready && phaseTimer.seconds() > AIM_WAIT_SEC) {
                    startVolley(tracker.hasTarget() ? " (" + whyNotAimed() + ", fired anyway)" : " on the odometry aim (no camera lock)");
                }
                break;
            }
            case FIRE: {
                int shot = counter.shotsTotal() - volleyStartShots;
                boolean done = (shot > 0 && counter.secSinceShot() > VOLLEY_DONE_SEC)
                        || (shot == 0 && phaseTimer.seconds() > NO_SHOT_SEC + gateWait)
                        || (END_AT_FOUR_SHOTS && shot >= BallCounter.CAPACITY)
                        || phaseTimer.seconds() > VOLLEY_MAX_SEC + gateWait;
                if (done) {
                    firing = false;
                    loaded = false;
                    scored += shot;
                    counter.set(0);
                    note(String.format(Locale.US, "%s: %d out%s", s.name, shot, firedOnTheMove ? " (started on the move)" : ""));
                    nextStep();
                }
                break;
            }
            case PARKED:
                break;
        }
    }

    /** Camera knows which cell is up and nothing on the hive is moving. */
    private boolean hiveLooksStill() {
        return tracker.hasTarget() && tracker.isTipConfirmed() && !tracker.isTipUnsettled();
    }

    private String whyNotAimed() {
        if (!tracker.isShotAllowed()) return tracker.shotBlockReason();
        if (turret.atRangeLimit()) return "turret at the end of its range";
        return "turret still settling";
    }

    /** Sensors, turret, launcher speed and the shooter, once per loop. */
    private void senseAndAct() {
        follower.update();
        drive.update();
        motion.update();
        tracker.update();
        turret.update(tracker, motion, 0);
        shooter.setTargetRpm(solver.update(tracker, turret, motion));
        boolean parked = phase == Phase.PARKED;
        shooter.setSpinning(!parked);
        shooter.setIntaking(intakeOn && !parked);
        shooter.setFeeding(firing && (phase != Phase.FIRE || phaseTimer.seconds() >= gateWait));
        shooter.update();
        counter.update(shooter);
        if (shooter.isAtSpeed()) light.set(IndicatorLight.GREEN);
        else if (turret.getState() == Turret.State.LOCKED) light.set(IndicatorLight.TEAL);
        else light.off();
        PoseStorage.save(follower.pose(), turret.getAngleDeg());   // teleop starts here, even after a crash
    }

    // ================= screen and log =================

    private void showTelemetry() {
        Step s = current();
        String doing;
        switch (phase) {
            case DRIVE: doing = s.job == Job.PICKUP ? "driving to the flower" : s.job == Job.PARK ? "driving to park" : "driving to shoot"; break;
            case CREEP: doing = "creeping into the flower, intake on"; break;
            case DWELL: doing = String.format(Locale.US, "picking up, %d counted", counter.grabsTotal() - pickupStartGrabs); break;
            case WAIT_PARTNER: doing = clock.seconds() < partnerSec
                    ? String.format(Locale.US, "partner shooting, %.1f s more", partnerSec - clock.seconds())
                    : hiveLooksStill() ? "hive is still, about to shoot" : "waiting for the hive to stop moving"; break;
            case AIM: doing = !shooter.isReadyToFeed() ? "waiting for the launcher" : "aiming, " + whyNotAimed(); break;
            case FIRE: doing = String.format(Locale.US, "shooting, %d out", counter.shotsTotal() - volleyStartShots); break;
            default: doing = "parked, done"; break;
        }
        telemetry.addData("Doing", doing);
        telemetry.addData("Step", phase == Phase.PARKED ? "done" : String.format(Locale.US, "%d of %d: %s", index + 1, route.size(), s.name));
        telemetry.addData("Time left", "%.1f s (park takes %.1f)", timeLeft(), parkCost(follower.pose()));
        telemetry.addData("Shot out", "%d this auto", scored);
        if (!lastNote.isEmpty()) telemetry.addData("Last", lastNote);
        telemetry.addLine();
        telemetry.addData("Shot", solver.describe());
        telemetry.addData("Launcher", "%.0f of %.0f RPM%s", shooter.getLauncherRpm(), shooter.getTargetRpm(),
                shooter.isReadyToFeed() ? ", ready" : "");
        telemetry.addData("Turret", "%s, %.1f deg off", turret.getState(), turret.getErrorDeg());
        telemetry.addData("Camera", !tracker.isConnected() ? "not connected" : tracker.hasTarget() ? "sees the hive" : "can't see the hive");
        Pose p = follower.pose();
        telemetry.addData("Robot", "x %.0f, y %.0f, %.0f deg (%s)", p.x(), p.y(), Math.toDegrees(p.heading()), drive.note());
        telemetry.update();
    }

    private void note(String what) {
        lastNote = what;
        log.add(String.format(Locale.US, "%5.1f s  %s", clock.seconds(), what));
    }

    private static String inches(double d) { return String.format(Locale.US, "%.0f in", d); }

    private void saveLog() {
        try {
            StringBuilder sb = new StringBuilder("CycleAuto, " + scored + " shots counted\n");
            for (String line : log) sb.append(line).append('\n');
            File f = new File(AppUtil.ROBOT_DATA_DIR, "cycle_auto_log.txt");
            //noinspection ResultOfMethodCallIgnored
            f.getParentFile().mkdirs();
            ReadWriteFile.writeFile(f, sb.toString());
        } catch (Exception ignored) {
        }
    }
}
