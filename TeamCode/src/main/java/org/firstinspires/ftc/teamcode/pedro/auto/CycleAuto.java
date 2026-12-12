package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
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
 * - Plow (servo "plow", see Plow.java) at the two flowers: stop out front, plow down, creep in
 *   slowly, wait for the pollen, back out with the plow down, plow up, carry on. At the garden too
 *   (GARDEN_PLOW): plow down far out at GARDEN_PLOW_DOWN_AT, creep slowly in, back up and push in
 *   once, then back straight out to GARDEN_PLOW_DOWN_AT and fold it up there.
 * - "Where does our partner's auto drive?": it stays off that half of our side. Pickups there are
 *   skipped and it shoots from a spot on our half instead.
 * - "Where do we park?": one end of the loading zone, leaving the other end for our partner.
 * - Writes cycle_auto_log.txt with the time of every step, to compare against the video.
 * - "Does our partner shoot first? Yes": it holds the preloads with the launcher spinning and the
 *   turret aimed, watching which cell of the hive is up. The moment the camera sees the hive tip
 *   (the up cell changes), it shoots at the new up cell, then goes to collect. If no tip is seen
 *   by the time picked in the menu, it shoots anyway.
 *
 * Spots are red-side numbers; blue is worked out from them. Shooting spots only need x and y,
 * the robot turns to face the hive on its own.
 */
@Autonomous(name = "CycleAuto", group = "auto", preselectTeleOp = "drive")
public class CycleAuto extends LinearOpMode {

    // ---------- route (red side, inches) ----------
    /** Where it shoots after the garden: across on the other side of our half, facing the hive.
     *  Was {30, 112}: moved 6 in back from the hive and 3 in toward the blue side after testing. */
    public static double[] SHOOT_AFTER_GARDEN = {42.7, 125.5};   // 12/4/26: 8 in back toward the far flower, 4 in toward the blue hive (was {38.7, 117.5}, before that {30.7, 117.5})
    /** Where it shoots after the alliance wall flower: backed out from the wall, facing the hive. */
    public static double[] SHOOT_AFTER_WALL_FLOWER = {20, 36};
    /** Where it shoots after the scoring side flower. */
    public static double[] SHOOT_AFTER_FAR_FLOWER = {42.7, 125.5};   // same spot as after the garden (was {38.7, 117.5})
    /** Every shooting spot above is moved this far straight back from the hive. They were about
     *  33 to 35 in from the near cell, which was too close to shoot the same way every time; 10 in
     *  back put them at about 43 to 45 in, which was too far, and 5 in (37 to 38 in) was still
     *  too far. 0 = the spots exactly as written above, about 32 to 33 in. Negative moves them
     *  closer still. */
    public static double SHOOT_BACK_IN = 0;   // was 5, before that 10
    /** Extra rounds of both flowers after the first, if time allows (the park timer cuts it short). */
    public static int EXTRA_ROUNDS = 2;
    /** The far flower (scoring side) pickup goes this much deeper than FieldMap's spot. It was
     *  stopping 1 to 2 in short. The approach point doesn't move, only how far it creeps in. */
    public static double FAR_FLOWER_DEEPER_IN = 2;
    /** Garden: turn to face the wall here, out from it, then creep straight in to GARDEN_PICKUP.
     *  It used to turn right at the wall and was too close. x lines the intake up with the outer ball. */
    public static double[] GARDEN_TURN = {9.8, 28, 270};
    public static double[] GARDEN_PICKUP = {9.8, 9.5, 270};
    /** Use the plow at the garden (CycleAuto only; SmartAuto and AutoTest don't). */
    public static boolean GARDEN_PLOW = true;
    /** With the plow: where it stops, folds the plow down, and later backs out to and folds it up.
     *  Far out from the wall on purpose, so the plow can't catch on anything while it swings.
     *  Test and move it closer (lower y) if the creep in takes too long. */
    public static double[] GARDEN_PLOW_DOWN_AT = {9.8, 36, 270};
    /** With the plow: stop this much farther from the wall than GARDEN_PICKUP, so the plow
     *  doesn't hit the wall. Lower it if it doesn't reach the pollen. */
    public static double GARDEN_PLOW_STOP_SHORT_IN = 6;
    /** With the plow: creep speed into the garden (slower than the flowers' 0.25). */
    public static double GARDEN_CREEP_POWER = 0.2;
    /** With the plow: give up creeping in after this long (it starts farther out than a flower). */
    public static double GARDEN_CREEP_MAX_SEC = 4.0;
    /** With the plow: back up and push in again this many times at the garden. */
    public static int GARDEN_PUMPS = 1;

    /** Parking: each end of the loading zone (red x 0 to 11, y 97 to 120), with about half the
     *  robot in it, so our partner fits at the other end. FieldMap's A and B overlap each other.
     *  Middle end = toward the middle of the field; corner end = by the back wall for red, the
     *  crowd wall for blue. */
    public static double[] PARK_MIDDLE_END = {16, 97, 90};    // was PARK_CROWD_END
    public static double[] PARK_CORNER_END = {16, 120, 270};  // was PARK_FAR_END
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
    /** At a flower (not the garden): once it's in, back up this far and push in again to shake
     *  more pollen loose. FLOWER_PUMPS is how many times; 0 turns it off. */
    public static int FLOWER_PUMPS = 1;
    public static double PUMP_BACK_IN = 4;
    /** Give up on each back-up or push-in after this long and carry on. */
    public static double PUMP_MAX_SEC = 0.8;
    /** Leave the flower early when the ball counter says 4 are in. The grab count isn't tuned yet. */
    public static boolean TRUST_GRAB_COUNT = false;

    /** Start shooting this close to the shooting spot, while still driving. 0 turns it off. */
    public static double SHOOT_EARLY_IN = 0;   // was 12. Shots on the move went wide on the far side; the preloads are shot standing still.
    // Shooting works the same way as LT in drive.java: only the launcher runs while it waits, the
    // gate opens once the launcher has been at speed GATE_AT_SPEED_LOOPS loops in a row and then
    // GATE_EXTRA_WAIT_SEC more (no waiting for the turret), feeder and intake hold their speed
    // while it shoots, and the gate closes right away when the volley ends. The waits are shorter
    // than drive's so the auto is faster.
    public static int GATE_AT_SPEED_LOOPS = 3;          // same as drive
    public static double GATE_EXTRA_WAIT_SEC = 0.25;    // drive waits 0.5
    /** The first volley (the preloads) waits longer: the launcher at speed this long first. */
    public static double FIRST_GATE_WAIT_SEC = 2.0;     // back to the original 2 s (was 1.25, then 0.25)
    /** Launcher speed for the preload shot (with SPEED_FROM_ODOMETRY off, for every shot). The
     *  camera speed from the distance was too hot and changed from volley to volley, mostly on
     *  the far side after the tip. */
    public static double LAUNCHER_RPM = 2300;   // was 2250
    /** true = speed from the distance to the hive (the shot table) instead of LAUNCHER_RPM. */
    public static boolean SPEED_FROM_DISTANCE = false;
    /** true = speed from the odometry distance to the cell we're aiming at: LAUNCHER_RPM at
     *  LAUNCHER_RPM_AT_IN (crowd wall start to the crowd-side cell, the preload shot that works),
     *  plus RPM_PER_IN for every inch farther (minus for closer). Odometry doesn't jump around like
     *  the camera distance did. The far-side spot is 39 in from the back cell but 71 in from the
     *  crowd-side cell, so one fixed speed can't hit both. false = LAUNCHER_RPM for every shot. */
    public static boolean SPEED_FROM_ODOMETRY = true;
    public static double LAUNCHER_RPM_AT_IN = 47;
    /** Starting guess from the shot table's slope (2200 at 36 in, 2450 at 60, 2750 at 84). */
    public static double RPM_PER_IN = 11;
    public static double MIN_LAUNCHER_RPM = 2100, MAX_LAUNCHER_RPM = 2700;
    /** Launcher PIDF for CycleAuto only (drive and the other autos keep Shooter's P 7, D 1, F 11.7). */
    public static double LAUNCHER_P = 7.0, LAUNCHER_I = 0.0, LAUNCHER_D = 1.0, LAUNCHER_F = 11.7;   // P was 6, D was 1.5
    // Old CycleAuto PIDF (Shooter's): P = 7.0, I = 0.0, D = 1.0, F = 11.7
    /** Feeder speed while the intake runs (driving between pickup and shooting), same as drive's RB. */
    public static double INTAKE_FEEDER_RPM = 60;
    /** Fire anyway if the launcher still isn't ready after this long at the spot. */
    public static double SPIN_UP_MAX_SEC = 2.0;         // was 4 (from the start of the auto)
    // drive stops when you press LT again; the auto stops by itself:
    public static double VOLLEY_DONE_SEC = 0.6;         // this long after the last ball (was 1.0)
    /** Same, for volleys after a pickup: those balls come in spread out along the intake, so the
     *  next one can take longer to reach the gate than with the preloads. */
    public static double PICKUP_VOLLEY_DONE_SEC = 1.0;
    public static double NO_SHOT_SEC = 1.0;             // no ball at all this long after the gate opens (was 1.5)
    public static double VOLLEY_MAX_SEC = 3.0;          // never longer than this (was 4.0)
    /** The gate stays open at least this long, whatever the ball count says. The count comes from
     *  the launcher slowing down, and a missed or extra count used to close the gate on the balls
     *  still going through. 4 balls take about 1 to 1.5 s. */
    public static double GATE_MIN_OPEN_SEC = 1.5;
    /** Shots at the far-side spot (SHOOT_AFTER_GARDEN / SHOOT_AFTER_FAR_FLOWER, across the field
     *  from the audience wall): keep the gate closed this much longer before feeding. Not the
     *  preloads, and not the near spot after the wall flower. */
    public static double FAR_SIDE_GATE_WAIT_SEC = 0.5;  // was 1.0
    /** End the volley the moment 4 shots are counted. */
    public static boolean END_AT_FOUR_SHOTS = true;

    /** Time a volley usually takes, for the park timer. */
    public static double SHOOT_EST_SEC = 2.0;
    /** Spare time the park timer keeps. */
    public static double PARK_MARGIN_SEC = 1.0;

    // ---------- menu ----------
    enum Plan {
        EVERYTHING("Everything: preloads, garden, both flowers, then flowers again until time runs out"),
        ONCE("One round: preloads, garden, both flowers, park"),
        GARDEN("Preloads and garden, park"),
        PRELOADS("Preloads only, park");
        final String label;
        Plan(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    enum FirstShot {
        US("No, we shoot right away"),
        PARTNER("Yes, hold our shots until the hive tips");
        final String label;
        FirstShot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    /** A start spot with a name that says what's next to it, which depends on the alliance. */
    private static class StartChoice {
        final StartSpot spot; final String label;
        StartChoice(StartSpot s, String l) { spot = s; label = l; }
        @Override public String toString() { return label; }
    }

    /** Which end of our side the partner's auto drives in. The garden end has the garden and the
     *  flower on our driver-station wall; the flower end has the flower on the far wall. */
    enum PartnerEnd { NONE, GARDEN_END, FLOWER_END }
    /** Loading zone end to park in. */
    enum ParkEnd { NEAREST, MIDDLE, CORNER }

    private static class PartnerChoice {
        final PartnerEnd end; final String label;
        PartnerChoice(PartnerEnd e, String l) { end = e; label = l; }
        @Override public String toString() { return label; }
    }

    private static class ParkChoice {
        final ParkEnd end; final String label;
        ParkChoice(ParkEnd e, String l) { end = e; label = l; }
        @Override public String toString() { return label; }
    }

    /** Red's garden is at the crowd wall, blue's at the back wall, so the names depend on the alliance. */
    private static String gardenWall(Alliance a) { return a == Alliance.RED ? "crowd wall" : "back wall"; }
    private static String flowerWall(Alliance a) { return a == Alliance.RED ? "back wall" : "crowd wall"; }

    private static PartnerChoice[] partnerChoices(Alliance a) {
        return new PartnerChoice[]{
                new PartnerChoice(PartnerEnd.NONE, "No, or it stays out of our way. We go everywhere"),
                new PartnerChoice(PartnerEnd.GARDEN_END, "Yes, at the garden end (" + gardenWall(a)
                        + "). We skip the garden and the wall flower"),
                new PartnerChoice(PartnerEnd.FLOWER_END, "Yes, at the far flower end (" + flowerWall(a)
                        + "). We skip the far flower")};
    }

    private static ParkChoice[] parkChoices(Alliance a) {
        return new ParkChoice[]{
                new ParkChoice(ParkEnd.NEAREST, "Whichever end is closer"),
                new ParkChoice(ParkEnd.MIDDLE, "End toward the middle of the field. Partner parks in the corner end"),
                new ParkChoice(ParkEnd.CORNER, "Corner end, by the " + flowerWall(a) + ". Partner parks at the middle end")};
    }

    private static StartChoice[] startChoices(Alliance a) {
        boolean red = a == Alliance.RED;
        return new StartChoice[]{
                new StartChoice(StartSpot.AUDIENCE_WALL, red
                        ? "Crowd wall, near our garden (garden first)"
                        : "Crowd wall, next to our flower (flowers first)"),
                new StartChoice(StartSpot.FAR_WALL, red
                        ? "Back wall, next to our flower (flowers first)"
                        : "Back wall, near our garden (garden first)")};
    }

    private enum Job { SHOOT, PICKUP, PARK }
    private enum Phase { DRIVE, PLOW_DOWN, CREEP, PUMP_BACK, PUMP_IN, DWELL, BACK_OUT, PLOW_UP, WAIT_PARTNER, AIM, FIRE, PARKED }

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
    private Plow plow;

    // ---------- run state ----------
    private Alliance alliance = Alliance.RED;
    private StartSpot start = StartSpot.AUDIENCE_WALL;
    private Plan plan = Plan.EVERYTHING;
    private boolean partnerFirst = false;
    private PartnerEnd partnerEnd = PartnerEnd.NONE;
    private ParkEnd parkEnd = ParkEnd.NEAREST;
    private double partnerSec = 0;
    private Pose startPose;
    private final List<Step> route = new ArrayList<>();
    private int index = 0;
    private Phase phase = Phase.DRIVE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private HiveTracker.Cell upAtStart = null;   // partner first: which cell was up before their shots
    private boolean firing = false, intakeOn = false, loaded = true, firedOnTheMove = false;
    private int unjamsLogged = 0;
    private int pumpsLeft = 0;
    private Pose plowDeep = null;          // deepest point in the flower, where backing out starts
    private boolean backOutPushing = false;
    // Launcher warm-up, counted the same way as drive.java
    private int atSpeedLoops = 0;
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private boolean warmedUp = false;
    private int volleyStartShots = 0, pickupStartGrabs = 0, scored = 0, volleys = 0;
    private double gateWait = 0;   // this volley's extra gate wait
    private boolean afterPickup = false;   // this volley is not the preloads
    private String lastNote = "", parkReason = "";
    private final List<String> log = new ArrayList<>();

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Prompter prompter = new Prompter(this);
        prompter.prompt("alliance", new OptionPrompt<>("Our alliance color", Alliance.RED, Alliance.BLUE))
                .prompt("start", () -> new OptionPrompt<>("Where is the robot sitting?",
                        startChoices(prompter.getOrDefault("alliance", Alliance.RED))))
                .prompt("plan", new OptionPrompt<>("What should it do?", Plan.class))
                .prompt("delay", new ValuePrompt<>("Wait before moving (seconds)", Integer.class, 0, 15, 0, 1))
                .prompt("first", new OptionPrompt<>("Does our partner shoot first?", FirstShot.class))
                .prompt("partnerSec", () -> prompter.getOrDefault("first", FirstShot.US) == FirstShot.PARTNER
                        ? new ValuePrompt<>("Longest to wait for the tip (seconds)", Integer.class, 1, 25, 10, 1)
                        : null)
                .prompt("partnerEnd", () -> new OptionPrompt<>("Does our partner's auto drive on our side of the field? If yes, which end? We stay out of that end so we don't crash",
                        partnerChoices(prompter.getOrDefault("alliance", Alliance.RED))))
                .prompt("park", () -> new OptionPrompt<>("Which end of our loading zone do we park in? Leave the other end for our partner",
                        parkChoices(prompter.getOrDefault("alliance", Alliance.RED))))
                .showSummary();
        while (opModeInInit() && !prompter.isCompleted()) prompter.run();
        alliance = prompter.getOrDefault("alliance", Alliance.RED);
        StartChoice picked = prompter.getOrDefault("start", null);
        start = picked == null ? StartSpot.AUDIENCE_WALL : picked.spot;
        plan = prompter.getOrDefault("plan", Plan.EVERYTHING);
        int delaySec = prompter.getOrDefault("delay", 0);
        partnerFirst = prompter.getOrDefault("first", FirstShot.US) == FirstShot.PARTNER;
        partnerSec = partnerFirst ? prompter.getOrDefault("partnerSec", 10) : 0;
        PartnerChoice pc = prompter.getOrDefault("partnerEnd", null);
        partnerEnd = pc == null ? PartnerEnd.NONE : pc.end;
        ParkChoice pk = prompter.getOrDefault("park", null);
        parkEnd = pk == null ? ParkEnd.NEAREST : pk.end;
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
        shooter.setLauncherPidf(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F);
        shooter.setDirectGate(true);            // gate open = shooting, closed = not: drive's timing
        shooter.setPauseBetweenBalls(false);    // same as drive
        shooter.setHoldFeedSpeed(true);         // same as drive
        shooter.setStageFeederRpm(INTAKE_FEEDER_RPM);
        counter = new BallCounter();
        tracker = new HiveTracker(hardwareMap, alliance);
        BallFinder finder = new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags
        finder.setHiveTiltDownDeg(CAMERA_DOWN_DEG);                                // ...5 deg lower than drive
        tracker.setCameraPitchDeg(HiveTracker.CAMERA_PITCH_DEG - CAMERA_DOWN_DEG);  // so heights and distance stay right
        turret = new Turret(hardwareMap, "axon");
        light = new IndicatorLight(hardwareMap, "light");
        plow = new Plow(hardwareMap);   // folds up now, in INIT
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
            telemetry.addData("Start", startChoices(alliance)[start == StartSpot.AUDIENCE_WALL ? 0 : 1]);
            telemetry.addData("Place it", placement());
            telemetry.addData("First drive", firstDrive());
            telemetry.addData("Plan", plan);
            telemetry.addData("Partner", partnerLine());
            telemetry.addData("Park", parkLine());
            if (partnerFirst) telemetry.addData("Partner first", "shoots when the hive tips (%s up now), or after %.0f s",
                    tracker.getUpCell() == null ? "don't know which cell" : cellName(tracker.getUpCell()), partnerSec);
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED, aiming by odometry only"
                    : tracker.hasTarget() ? "sees our hive"
                    : tracker.seesOtherHive() ? "sees the OTHER alliance's hive. Wrong alliance? X blue, B red"
                    : "can't see our hive");
            if (!light.isConnected()) telemetry.addLine("No \"light\" servo in the config, so the light is off.");
            if (!plow.isConnected()) telemetry.addLine("No \"plow\" servo in the config, flowers are picked up without it.");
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
        note(alliance + ", " + startChoices(alliance)[start == StartSpot.AUDIENCE_WALL ? 0 : 1]
                + ", " + plan + ". Placed: " + placement() + ". First drive: " + firstDrive());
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
                if (phase == Phase.BACK_OUT || phase == Phase.PLOW_UP) {
                    // Plow still in or near the flower: finish backing out first, park right after.
                } else if (plow.isDown()) {
                    note("time to park, backing out of the flower first");
                    startBackOut(current());
                } else {
                    jumpToPark();
                }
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
        if (inPartnerHalf(pickupSpot(f))) return;   // that's where our partner drives
        String name = f == Flower.GARDEN ? "garden" : f == Flower.ALLIANCE_WALL ? "wall flower" : "far flower";
        route.add(new Step("pick up at the " + name, Job.PICKUP, f, pickupSpot(f)));
        route.add(new Step("shoot after the " + name, Job.SHOOT, null, shootSpotAfter(f)));
    }

    /** Where the intake ends up at a pickup. */
    private Pose pickupSpot(Flower f) {
        if (f == Flower.GARDEN) {
            Pose g = map.pose(GARDEN_PICKUP);
            if (!plowAt(f)) return g;
            // Plow down: stop short of the wall, straight back along the heading.
            return new Pose(g.x() - GARDEN_PLOW_STOP_SHORT_IN * Math.cos(g.heading()),
                    g.y() - GARDEN_PLOW_STOP_SHORT_IN * Math.sin(g.heading()), g.heading());
        }
        Pose p = map.flower(f);
        if (f != Flower.SCORING_SIDE) return p;
        return new Pose(p.x() + FAR_FLOWER_DEEPER_IN * Math.cos(p.heading()),
                p.y() + FAR_FLOWER_DEEPER_IN * Math.sin(p.heading()), p.heading());
    }

    /** Where it turns to face a pickup before creeping in. */
    private Pose approachFor(Flower f) {
        if (f == Flower.GARDEN) return map.pose(plowAt(f) ? GARDEN_PLOW_DOWN_AT : GARDEN_TURN);
        return map.flowerApproach(f);
    }

    /** In the end of our side the partner said they use. In red coordinates the garden end is y
     *  under 72 (blue is red turned around, so its garden end is at the back wall). */
    private boolean inPartnerHalf(Pose p) {
        if (partnerEnd == PartnerEnd.NONE) return false;
        double redY = alliance == Alliance.BLUE ? 144 - p.y() : p.y();
        return (redY < 72) == (partnerEnd == PartnerEnd.GARDEN_END);
    }

    /** INIT line: what the partner choice means for our route, in plain words. */
    private String partnerLine() {
        if (partnerEnd == PartnerEnd.NONE) return "not on our side, we go everywhere";
        List<String> skip = new ArrayList<>();
        if (inPartnerHalf(pickupSpot(Flower.GARDEN))) skip.add("garden");
        if (inPartnerHalf(pickupSpot(Flower.ALLIANCE_WALL))) skip.add("wall flower");
        if (inPartnerHalf(pickupSpot(Flower.SCORING_SIDE))) skip.add("far flower");
        String end = partnerEnd == PartnerEnd.GARDEN_END ? "garden end (" + gardenWall(alliance) + ")"
                : "far flower end (" + flowerWall(alliance) + ")";
        return "drives at the " + end + ". We skip the " + String.join(" and the ", skip)
                + " and shoot from the other end";
    }

    /** INIT line: where we park and where that leaves room for the partner. */
    private String parkLine() {
        if (parkEnd == ParkEnd.MIDDLE) return "loading zone, end toward the middle. Partner parks in the corner end";
        if (parkEnd == ParkEnd.CORNER) return "loading zone, corner end by the " + flowerWall(alliance) + ". Partner parks at the middle end";
        return "loading zone, whichever end is closer when we get there";
    }

    /** A shooting spot turned to face the hive, moved to our half if the partner uses the other. */
    private Pose shootSpotAfter(Flower f) {
        double[] xy = f == Flower.GARDEN ? SHOOT_AFTER_GARDEN
                : f == Flower.ALLIANCE_WALL ? SHOOT_AFTER_WALL_FLOWER : SHOOT_AFTER_FAR_FLOWER;
        Pose first = shootSpotAt(xy);
        if (!inPartnerHalf(first)) return first;
        // The usual spot is in the partner's half: use the spot in the other half.
        return shootSpotAt(xy[1] < 72 ? SHOOT_AFTER_FAR_FLOWER : SHOOT_AFTER_WALL_FLOWER);
    }

    private Pose shootSpotAt(double[] xy) {
        double hx = FieldMap.HIVE_FACE_X, hy = (FieldMap.AUDIENCE_CELL[1] + FieldMap.FAR_CELL[1]) / 2;
        // Step back from the hive along the line to its center, staying 12 in off the walls.
        double away = Math.hypot(xy[0] - hx, xy[1] - hy);
        double x = xy[0], y = xy[1];
        if (away > 0) {
            x = Range.clip(x + (x - hx) / away * SHOOT_BACK_IN, 12, 132);
            y = Range.clip(y + (y - hy) / away * SHOOT_BACK_IN, 12, 132);
        }
        double deg = Math.toDegrees(Math.atan2(hy - y, hx - x));
        return map.pose(new double[]{x, y, deg});
    }

    private Pose parkFrom(Pose p) {
        Pose a = map.pose(PARK_MIDDLE_END), b = map.pose(PARK_CORNER_END);
        if (parkEnd == ParkEnd.MIDDLE) return a;
        if (parkEnd == ParkEnd.CORNER) return b;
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
            double t = drive.estimateSec(from, approach) + drive.estimateSec(approach, in) + PICKUP_DWELL_SEC + plowExtraSec(s.flower) + pumpSec(s.flower);
            Pose shot = nextShootSpot(i);
            return shot == null ? t + parkCost(in) : t + drive.estimateSec(in, shot) + SHOOT_EST_SEC + parkCost(shot);
        }
        return parkCost(from);
    }


    /** Partner shoots first: the wait before our preloads (only the first step, before any volley). */
    private double partnerWait(int i) {
        return partnerFirst && i == 0 && volleys == 0 ? Math.max(0, partnerSec - clock.seconds()) : 0;
    }

    private double estimateRouteSec(Pose from) {
        double t = partnerFirst ? partnerSec : 0;
        for (Step s : route) {
            if (s.job == Job.SHOOT) {
                if (s.spot != null) { t += drive.estimateSec(from, s.spot); from = s.spot; }
                t += SHOOT_EST_SEC;
            } else if (s.job == Job.PICKUP) {
                Pose approach = approachFor(s.flower);
                t += drive.estimateSec(from, approach) + drive.estimateSec(approach, s.spot) + PICKUP_DWELL_SEC + plowExtraSec(s.flower) + pumpSec(s.flower);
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
        if (s.job != Job.PICKUP) plow.up();   // the plow is only ever down at a flower
        switch (s.job) {
            case SHOOT:
                if (s.spot == null) {
                    drive.holdHere();
                    if (partnerFirst && index == 0 && volleys == 0) {
                        upAtStart = tracker.isTipConfirmed() ? tracker.getUpCell() : null;
                        note("waiting for the hive to tip, " + (upAtStart == null ? "up cell not seen yet" : cellName(upAtStart) + " up"));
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
                // Flowers with the plow: stop out front so the plow can fold down before creeping in.
                drive.goTo(approachFor(s.flower), DRIVE_POWER, s.flower != Flower.GARDEN && !plowAt(s.flower));
                phase = Phase.DRIVE;
                break;
            case PARK:
                intakeOn = false;
                drive.goTo(parkFrom(here), DRIVE_POWER, false);
                phase = Phase.DRIVE;
                break;
        }
    }

    /** Back straight out of the flower with the plow down, measured from where the robot is now. */
    private void startBackOut(Step s) {
        plowDeep = follower.pose();
        backOutPushing = false;
        drive.goTo(backOutTarget(s), Plow.BACK_OUT_POWER, false);
        phaseTimer.reset();
        phase = Phase.BACK_OUT;
    }

    /** Back up PUMP_BACK_IN from the pickup spot, straight toward where it came in from. */
    private void startPumpBack(Step s) {
        Pose in = s.spot, out = approachFor(s.flower);
        double dx = out.x() - in.x(), dy = out.y() - in.y(), len = Math.hypot(dx, dy);
        Pose back = len < 1e-6 ? in
                : new Pose(in.x() + dx / len * PUMP_BACK_IN, in.y() + dy / len * PUMP_BACK_IN, in.heading());
        drive.goTo(back, creepPower(s.flower), false);
        phaseTimer.reset();
        phase = Phase.PUMP_BACK;
    }

    /** Whether the plow goes down at this pickup (the garden only in CycleAuto, with GARDEN_PLOW). */
    private static boolean plowAt(Flower f) { return f == Flower.GARDEN ? GARDEN_PLOW : Plow.usedAt(f); }

    /** Extra time the plow adds at a pickup, for the park timer. */
    private static double plowExtraSec(Flower f) {
        if (!plowAt(f)) return 0;
        return 2 * Plow.FOLD_SEC + 1.0 + (f == Flower.GARDEN ? 1.5 : 0);   // the garden creep starts farther out
    }

    /** Creep speed at a pickup: slower with the plow down, slowest at the garden. */
    private double creepPower(Flower f) {
        if (!plowAt(f)) return INTAKE_POWER;
        return f == Flower.GARDEN ? GARDEN_CREEP_POWER : Plow.CREEP_POWER;
    }

    private static double creepMaxSec(Flower f) { return f == Flower.GARDEN && plowAt(f) ? GARDEN_CREEP_MAX_SEC : CREEP_MAX_SEC; }

    /** Back-up-and-push-in count at a pickup. The garden only with the plow. */
    private static int pumpsAt(Flower f) {
        if (f != Flower.GARDEN) return FLOWER_PUMPS;
        return plowAt(f) ? GARDEN_PUMPS : 0;
    }

    /** Time the back-up-and-push-in adds at a pickup, for the park timer. */
    private static double pumpSec(Flower f) { return pumpsAt(f) * 2 * PUMP_MAX_SEC * 0.75; }

    /** Where it backs out to with the plow down: the garden goes back to where the plow came down. */
    private Pose backOutTarget(Step s) {
        if (s.flower == Flower.GARDEN) {
            Pose o = approachFor(Flower.GARDEN);
            return new Pose(o.x(), o.y(), s.spot.heading());
        }
        return Plow.backOutTarget(plowDeep, s.spot.heading());
    }

    /** How far back from the deepest point before the plow folds up. */
    private double foldAfterIn(Step s) {
        if (s.flower == Flower.GARDEN) return Math.max(Plow.CLEAR_IN, plowDeep.distance(backOutTarget(s)) - 2);
        return Plow.CLEAR_IN;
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
        gateWait = volleys > 0 && isFarSideShot(current()) ? FAR_SIDE_GATE_WAIT_SEC : 0;
        afterPickup = volleys > 0;
        volleys++;
        intakeOn = true;
        volleyStartShots = counter.shotsTotal();
        counter.resetShotTimer();
        phaseTimer.reset();
        phase = Phase.FIRE;
        note("firing" + how + ", " + shotInfo());
    }

    /** A shooting step at a spot in the far half of the field (red numbers, y over 72). */
    private boolean isFarSideShot(Step s) {
        if (s.job != Job.SHOOT || s.spot == null) return false;
        double redY = alliance == Alliance.BLUE ? 144 - s.spot.y() : s.spot.y();
        return redY > 72;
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
                    if (!there && close && warmedUp && aimOk()) {
                        firedOnTheMove = true;
                        startVolley(String.format(Locale.US, " on the move, %.0f in out", drive.distanceToTarget()));
                    } else if (there) {
                        if (stuck) note("stopped " + inches(drive.distanceToTarget()) + " short of the shooting spot, shooting from here");
                        phaseTimer.reset();
                        phase = Phase.AIM;
                    }
                } else if (s.job == Job.PICKUP && there) {
                    if (stuck) note("stopped short of the flower, creeping in from here");
                    phaseTimer.reset();
                    if (plowAt(s.flower)) {
                        drive.holdHere();
                        plow.down();
                        phase = Phase.PLOW_DOWN;
                    } else {
                        drive.goTo(s.spot, INTAKE_POWER, false);
                        phase = Phase.CREEP;
                    }
                } else if (s.job == Job.PARK && there) {
                    drive.holdHere();
                    note("parked" + (parkReason.isEmpty() ? "" : " (" + parkReason + ")"));
                    phase = Phase.PARKED;
                }
                break;
            }
            case PLOW_DOWN:
                if (plow.isSettled()) {
                    drive.goTo(s.spot, creepPower(s.flower), false);   // slow, plow down
                    phaseTimer.reset();
                    phase = Phase.CREEP;
                }
                break;
            case CREEP:
                if (drive.arrived() || stuck || phaseTimer.seconds() > creepMaxSec(s.flower)) {
                    drive.holdHere();
                    pickupStartGrabs = counter.grabsTotal();
                    pumpsLeft = pumpsAt(s.flower);
                    phaseTimer.reset();
                    if (pumpsLeft > 0) startPumpBack(s);
                    else phase = Phase.DWELL;
                }
                break;
            case PUMP_BACK:   // back up a little at the flower...
                if (drive.arrived() || stuck || phaseTimer.seconds() > PUMP_MAX_SEC) {
                    drive.goTo(s.spot, creepPower(s.flower), false);
                    phaseTimer.reset();
                    phase = Phase.PUMP_IN;
                }
                break;
            case PUMP_IN:     // ...and push back in to get the rest of the pollen
                if (drive.arrived() || stuck || phaseTimer.seconds() > PUMP_MAX_SEC) {
                    pumpsLeft--;
                    phaseTimer.reset();
                    if (pumpsLeft > 0) startPumpBack(s);
                    else { drive.holdHere(); phase = Phase.DWELL; }
                }
                break;
            case DWELL: {
                int got = counter.grabsTotal() - pickupStartGrabs;
                if (phaseTimer.seconds() > PICKUP_DWELL_SEC || (TRUST_GRAB_COUNT && counter.isFull())) {
                    loaded = true;   // shoot after every pickup, the grab count can miss
                    note(s.name + ": counted " + got + " in");
                    if (plow.isDown()) {
                        startBackOut(s);   // back straight out with the plow still down, then fold it up
                    } else {
                        nextStep();
                    }
                }
                break;
            }
            case BACK_OUT: {
                // Fold the plow only once the robot is really out: CLEAR_IN back from the deepest point.
                // Slowing down or "stuck" doesn't count any more (that's the plow dragging, still in).
                double backed = follower.pose().distance(plowDeep);
                if (backed >= foldAfterIn(s)) {
                    drive.holdHere();
                    plow.up();
                    phase = Phase.PLOW_UP;
                } else if (phaseTimer.seconds() > Plow.BACK_OUT_MAX_SEC) {
                    note(String.format(Locale.US, "only got %.0f in out of the flower in %.0f s, lifting the plow anyway",
                            backed, Plow.BACK_OUT_MAX_SEC));
                    drive.holdHere();
                    plow.up();
                    phase = Phase.PLOW_UP;
                } else if (!backOutPushing && (stuck || !drive.isDriving())) {
                    backOutPushing = true;   // the plow is dragging: back out harder
                    note(String.format(Locale.US, "plow dragging %.0f in out, backing out harder", backed));
                    drive.goTo(backOutTarget(s), Plow.BACK_OUT_PUSH_POWER, false);
                }
                break;
            }
            case PLOW_UP:
                if (plow.isSettled()) nextStep();
                break;
            case WAIT_PARTNER: {
                // Launcher spins and the turret stays aimed the whole time. When the partner's balls tip
                // the hive, the up cell changes: shoot right then (AIM fires as soon as the launcher
                // is at speed, which it already is from waiting).
                HiveTracker.Cell up = tracker.isTipConfirmed() ? tracker.getUpCell() : null;
                if (upAtStart == null && up != null) upAtStart = up;   // first good look, if INIT didn't get one
                if (upAtStart != null && up != null && up != upAtStart) {
                    note("hive tipped, " + cellName(up) + " up now, shooting");
                    phaseTimer.reset();
                    phase = Phase.AIM;
                } else if (clock.seconds() >= partnerSec) {
                    note(String.format(Locale.US, "no tip seen in %.0f s, shooting anyway", partnerSec));
                    phaseTimer.reset();
                    phase = Phase.AIM;
                }
                break;
            }
            case AIM: {
                // Like LT in drive: fire as soon as the launcher is warmed up, without waiting for the turret.
                if (warmedUp) {
                    startVolley(aimOk() ? "" : tracker.hasTarget() ? " (" + whyNotAimed() + ")" : " on the odometry aim (no camera lock)");
                } else if (phaseTimer.seconds() > SPIN_UP_MAX_SEC) {
                    startVolley(String.format(Locale.US, " with the launcher only at %.0f of %.0f RPM",
                            shooter.getLauncherRpm(), shooter.getTargetRpm()));
                }
                break;
            }
            case FIRE: {
                int shot = counter.shotsTotal() - volleyStartShots;
                double open = phaseTimer.seconds() - gateWait;   // how long the gate has been open
                boolean minDone = open >= GATE_MIN_OPEN_SEC;
                String why = null;
                if (open >= VOLLEY_MAX_SEC) why = "time limit";
                else if (minDone && END_AT_FOUR_SHOTS && shot >= BallCounter.CAPACITY) why = "4 counted";
                else if (minDone && shot > 0 && counter.secSinceShot() > (afterPickup ? PICKUP_VOLLEY_DONE_SEC : VOLLEY_DONE_SEC))
                    why = "no more balls";
                else if (minDone && shot == 0 && open > NO_SHOT_SEC) why = "no ball seen";
                if (why != null) {
                    firing = false;
                    loaded = false;
                    scored += shot;
                    counter.set(0);
                    note(String.format(Locale.US, "%s: %d out, gate open %.1f s, closed: %s%s, %s", s.name, shot, open, why,
                            firedOnTheMove ? " (started on the move)" : "", shotInfo()));
                    nextStep();
                }
                break;
            }
            case PARKED:
                break;
        }
    }

    /** Distance and launcher speed for the log and the screen. */
    private String shotInfo() {
        if (SPEED_FROM_DISTANCE) return solver.describe();
        double speed = Math.hypot(motion.getRobotVxForward(), motion.getRobotVyLeft());
        String moving = speed > 3 ? String.format(Locale.US, ", robot moving %.0f in/s", speed) : "";
        if (SPEED_FROM_ODOMETRY) return String.format(Locale.US, "%.0f RPM for %.0f in to the %s%s",
                launcherRpm(), aimDistanceIn(), aimCellName(), moving);
        double d = solver.getDistance();
        return String.format(Locale.US, "%.0f RPM (fixed)%s%s", LAUNCHER_RPM,
                Double.isNaN(d) ? "" : String.format(Locale.US, ", %.0f in from the hive", d), moving);
    }

    /** The cell we're aiming at: the camera's pick, else the up cell, else null (hive middle). */
    private HiveTracker.Cell aimCell() {
        return tracker.getTargetCell() != null ? tracker.getTargetCell() : tracker.getUpCell();
    }

    private String aimCellName() {
        HiveTracker.Cell c = aimCell();
        return c == null ? "middle of the hive" : cellName(c);
    }

    /** Odometry distance from the robot to the cell we're aiming at. */
    private double aimDistanceIn() {
        HiveTracker.Cell c = aimCell();
        double[] t = c != null ? map.cellPosition(c) : map.hiveCenter();
        Pose p = follower.pose();
        return Math.hypot(t[0] - p.x(), t[1] - p.y());
    }

    private double launcherRpm() {
        if (!SPEED_FROM_ODOMETRY) return LAUNCHER_RPM;
        return Range.clip(LAUNCHER_RPM + RPM_PER_IN * (aimDistanceIn() - LAUNCHER_RPM_AT_IN),
                MIN_LAUNCHER_RPM, MAX_LAUNCHER_RPM);
    }

    /** Where the code thinks the robot starts, in words, so the drive team can check it in INIT. */
    private String placement() {
        Pose p = startPose;
        return String.format(Locale.US, "%s, %.0f in from the middle toward the %s wall, intake facing the %s",
                p.y() < 72 ? "crowd wall" : "back wall", Math.abs(p.x() - 72), p.x() < 72 ? "red" : "blue",
                wallFacing(p.heading()));
    }

    private static String wallFacing(double headingRad) {
        double d = ((Math.toDegrees(headingRad) % 360) + 360) % 360;
        if (d >= 45 && d < 135) return "back wall";
        if (d >= 135 && d < 225) return "red wall";
        if (d >= 225 && d < 315) return "crowd wall";
        return "blue wall";
    }

    /** Which way the first drive goes, from the robot's point of view. */
    private String firstDrive() {
        for (Step st : route) {
            Pose t = st.job == Job.PICKUP ? approachFor(st.flower) : st.spot;
            if (t == null) continue;
            double dx = t.x() - startPose.x(), dy = t.y() - startPose.y(), h = startPose.heading();
            double ahead = Math.cos(h) * dx + Math.sin(h) * dy;
            double left = -Math.sin(h) * dx + Math.cos(h) * dy;
            return String.format(Locale.US, "%s, %.0f in to the robot's %s and %.0f in %s",
                    st.name, Math.abs(left), left >= 0 ? "LEFT" : "RIGHT",
                    Math.abs(ahead), ahead >= 0 ? "ahead" : "back");
        }
        return "none";
    }

    private static String cellName(HiveTracker.Cell c) {
        return c == HiveTracker.Cell.AUDIENCE ? "crowd-side cell" : "back cell";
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
        double tableRpm = solver.update(tracker, turret, motion);   // keeps the distance up to date either way
        shooter.setTargetRpm(SPEED_FROM_DISTANCE ? tableRpm : launcherRpm());
        boolean parked = phase == Phase.PARKED;
        shooter.setSpinning(!parked);
        // Like drive's LT: only the launcher runs while it waits to shoot (intake and feeder off).
        boolean waitingToShoot = phase == Phase.AIM || phase == Phase.WAIT_PARTNER || phase == Phase.FIRE;
        shooter.setIntaking(intakeOn && !parked && !waitingToShoot);
        shooter.setFeeding(firing && (phase != Phase.FIRE || phaseTimer.seconds() >= gateWait));
        shooter.update();
        // Warm-up, same as drive: at speed GATE_AT_SPEED_LOOPS loops in a row, then GATE_EXTRA_WAIT_SEC more.
        atSpeedLoops = shooter.isAtSpeed() ? atSpeedLoops + 1 : 0;
        if (atSpeedLoops == 1) atSpeedTimer.reset();
        // The first volley (the preloads) waits FIRST_GATE_WAIT_SEC instead.
        double gateExtra = volleys == 0 ? FIRST_GATE_WAIT_SEC : GATE_EXTRA_WAIT_SEC;
        warmedUp = atSpeedLoops >= GATE_AT_SPEED_LOOPS && atSpeedTimer.seconds() >= gateExtra;
        if (shooter.getUnjamCount() > unjamsLogged) {
            unjamsLogged = shooter.getUnjamCount();
            note("ball stuck at the gate, backed the feeder off (" + unjamsLogged + " so far)");
        }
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
            case PLOW_DOWN: doing = "folding the plow down"; break;
            case CREEP: doing = plow.isDown() ? "creeping into the flower, plow down, intake on" : "creeping in, intake on"; break;
            case BACK_OUT: doing = "backing out, plow still down"; break;
            case PUMP_BACK: doing = "backing up a little to shake more pollen loose"; break;
            case PUMP_IN: doing = "pushing back into the flower"; break;
            case PLOW_UP: doing = "folding the plow up"; break;
            case DWELL: doing = String.format(Locale.US, "picking up, %d counted", counter.grabsTotal() - pickupStartGrabs); break;
            case WAIT_PARTNER: doing = String.format(Locale.US, "waiting for the hive to tip (%s up), shoots anyway in %.1f s",
                    upAtStart == null ? "up cell not seen yet" : cellName(upAtStart), Math.max(0, partnerSec - clock.seconds())); break;
            case AIM: doing = "waiting for the launcher to be at speed"; break;
            case FIRE: doing = String.format(Locale.US, "shooting, %d out", counter.shotsTotal() - volleyStartShots); break;
            default: doing = "parked, done"; break;
        }
        telemetry.addData("Doing", doing);
        telemetry.addData("Step", phase == Phase.PARKED ? "done" : String.format(Locale.US, "%d of %d: %s", index + 1, route.size(), s.name));
        telemetry.addData("Time left", "%.1f s (park takes %.1f)", timeLeft(), parkCost(follower.pose()));
        telemetry.addData("Shot out", "%d this auto", scored);
        if (!lastNote.isEmpty()) telemetry.addData("Last", lastNote);
        telemetry.addLine();
        telemetry.addData("Shot", shotInfo());
        telemetry.addData("Launcher", "%.0f of %.0f RPM%s", shooter.getLauncherRpm(), shooter.getTargetRpm(),
                warmedUp ? ", ready" : "");
        telemetry.addData("Turret", "%s, %.1f deg off", turret.getState(), turret.getErrorDeg());
        if (unjamsLogged > 0) telemetry.addData("Jams cleared", unjamsLogged);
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
