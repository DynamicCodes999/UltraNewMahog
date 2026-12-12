package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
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
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Cell;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Shoots the preloads, then the garden and both flowers with a volley after each, then parks.
 * Starting by our flower, it does the flowers first.
 *
 * It keeps count of which hive cell is up and how many balls the next tip needs (3 for the
 * first, 8 after that), believes the camera over its own count, and shoots from the spot next
 * to the up cell. The menu starts with what our partner does, and INIT shows the whole plan.
 * Spots are red numbers. Blue is red turned 180 degrees.
 */
@Autonomous(name = "CycleAuto", group = "auto", preselectTeleOp = "drive")
public class CycleAuto extends LinearOpMode {

    // Spots (red, inches)
    public static double[] SHOOT_BY_CROWD_CELL = {20, 36};
    public static double[] SHOOT_BY_BACK_CELL = {42.7, 125.5};
    public static double[] GARDEN_TURN = {9.8, 28, 270};
    public static double[] GARDEN_PICKUP = {9.8, 9.5, 270};
    public static double[] GARDEN_PLOW_DOWN_AT = {9.8, 24, 270};   // was 36
    public static double[] PARK_MIDDLE_END = {16, 97, 90};
    public static double[] PARK_CORNER_END = {16, 120, 270};
    public static double FAR_FLOWER_DEEPER_IN = 2;
    public static double GARDEN_PLOW_STOP_SHORT_IN = 5;   // was 6
    public static int EXTRA_ROUNDS = 2;

    // Partner menu questions. Off: no partner questions, and we act as if the partner does nothing.
    public static boolean PARTNER_OPTIONS = false;

    // Hive
    public static boolean SHOOT_BY_UP_CELL = true;   // false: back spot after the garden and far flower, crowd spot after the wall flower
    public static int FIRST_TIP_BALLS = 3, NEXT_TIP_BALLS = 8;
    public static double HIT_RATE = 1.0;
    // The preload volley always counts as a tip, even if the ball counter missed some shots
    // or the camera still reads the old cell up. Go shoot the other cell next.
    public static boolean PRELOADS_ALWAYS_TIP = true;
    public static int PARTNER_PRELOADS = 4;
    public static double PRELOADS_MAX_IN = 65;       // up cell farther than this: drive to its spot before the preloads
    public static double SWITCH_SPOT_MIN_IN = 30;
    public static double TIP_PAUSE_MAX_SEC = 1.0;

    // Pickups
    public static double INTAKE_POWER = 0.35;
    public static double CREEP_MAX_SEC = 2.0;
    public static double PICKUP_DWELL_SEC = 1.5;
    public static int FLOWER_PUMPS = 1;
    public static double PUMP_BACK_IN = 4;
    public static double PUMP_MAX_SEC = 0.8;
    public static boolean TRUST_GRAB_COUNT = false;
    public static boolean GARDEN_PLOW = true;
    public static double GARDEN_CREEP_POWER = 0.2;
    public static double GARDEN_CREEP_MAX_SEC = 4.0;
    public static int GARDEN_PUMPS = 1;

    // Shooting
    public static double LAUNCHER_RPM = 2300;
    public static boolean SPEED_FROM_ODOMETRY = true;
    public static double LAUNCHER_RPM_AT_IN = 47;
    public static double RPM_PER_IN = 11;
    public static double MIN_LAUNCHER_RPM = 2100, MAX_LAUNCHER_RPM = 2700;
    public static boolean SPEED_FROM_DISTANCE = false;
    public static double LAUNCHER_P = 7.0, LAUNCHER_I = 0.0, LAUNCHER_D = 1.0, LAUNCHER_F = 11.7;
    public static double INTAKE_FEEDER_RPM = 60;
    public static double SHOOT_EARLY_IN = 0;
    public static int GATE_AT_SPEED_LOOPS = 3;
    public static double GATE_EXTRA_WAIT_SEC = 0.25;
    public static double FIRST_GATE_WAIT_SEC = 2.0;
    public static double FAR_SIDE_GATE_WAIT_SEC = 0.5;
    public static double SPIN_UP_MAX_SEC = 2.0;
    public static double VOLLEY_DONE_SEC = 0.6;
    public static double PICKUP_VOLLEY_DONE_SEC = 1.0;
    public static double NO_SHOT_SEC = 1.0;
    public static double VOLLEY_MAX_SEC = 3.0;
    public static double GATE_MIN_OPEN_SEC = 1.5;
    public static boolean END_AT_FOUR_SHOTS = true;
    public static double CAMERA_DOWN_DEG = 5;

    // Time
    public static double AUTO_LENGTH_SEC = 30;
    public static double DRIVE_POWER = 1.0;
    public static double SHOOT_EST_SEC = 2.0;
    public static double PARK_MARGIN_SEC = 1.0;

    // ---------- menu ----------

    enum Scenario { NOTHING, SHOOTS_FIRST, SHOOTS_TOO, GARDEN_END, FLOWER_END, EVERYWHERE, CUSTOM }
    enum Area { NONE, GARDEN_END, FLOWER_END }
    enum ParkEnd { NEAREST, MIDDLE, CORNER }

    enum Plan {
        EVERYTHING("Everything: preloads, garden, both flowers, then flowers again until time runs out"),
        ONCE("One round: preloads, garden, both flowers, park"),
        GARDEN("Preloads and garden, park"),
        PRELOADS("Preloads only, park");
        final String label;
        Plan(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    enum Shots {
        NO("No"),
        BEFORE_US("Yes, before us. We wait for the tip"),
        WITH_US("Yes, at the same time as us or later. We don't wait");
        final String label;
        Shots(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    private static class Choice<T> {
        final T value; final String label;
        Choice(T value, String label) { this.value = value; this.label = label; }
        @Override public String toString() { return label; }
    }

    @SafeVarargs
    private static <T> Choice<T>[] options(Choice<T>... choices) { return choices; }

    private static String gardenWall(Alliance a) { return a == Alliance.RED ? "crowd wall" : "back wall"; }
    private static String flowerWall(Alliance a) { return a == Alliance.RED ? "back wall" : "crowd wall"; }

    private static Choice<StartSpot>[] startChoices(Alliance a) {
        boolean red = a == Alliance.RED;
        return options(
                new Choice<>(StartSpot.AUDIENCE_WALL, red
                        ? "Crowd wall, near our garden (garden first)"
                        : "Crowd wall, next to our flower (flowers first)"),
                new Choice<>(StartSpot.FAR_WALL, red
                        ? "Back wall, next to our flower (flowers first)"
                        : "Back wall, near our garden (garden first)"));
    }

    private static Choice<Scenario>[] scenarioChoices(Alliance a) {
        return options(
                new Choice<>(Scenario.NOTHING, "Nothing, or it only parks. We do everything"),
                new Choice<>(Scenario.SHOOTS_FIRST, "Shoots its preloads first, then stays clear. We wait for the tip, then do everything"),
                new Choice<>(Scenario.SHOOTS_TOO, "Shoots its preloads at the same time as us or later. We don't wait"),
                new Choice<>(Scenario.GARDEN_END, "Picks up at our garden end (" + gardenWall(a) + "). We skip the garden and the wall flower"),
                new Choice<>(Scenario.FLOWER_END, "Picks up at our far flower (" + flowerWall(a) + "). We skip the far flower"),
                new Choice<>(Scenario.EVERYWHERE, "Drives all over our side. We shoot the preloads and park"),
                new Choice<>(Scenario.CUSTOM, "Something else. Ask me each question"));
    }

    private static Choice<Area>[] areaChoices(Alliance a) {
        return options(
                new Choice<>(Area.NONE, "No, or it stays out of our way. We go everywhere"),
                new Choice<>(Area.GARDEN_END, "Yes, at the garden end (" + gardenWall(a) + "). We skip the garden and the wall flower"),
                new Choice<>(Area.FLOWER_END, "Yes, at the far flower end (" + flowerWall(a) + "). We skip the far flower"));
    }

    private static Choice<ParkEnd>[] parkChoices(Alliance a) {
        return options(
                new Choice<>(ParkEnd.NEAREST, "Whichever end is closer"),
                new Choice<>(ParkEnd.MIDDLE, "End toward the middle of the field"),
                new Choice<>(ParkEnd.CORNER, "Corner end, by the " + flowerWall(a)));
    }

    // ---------- route ----------

    private enum Job { SHOOT, PICKUP, PARK }
    private enum Phase { DRIVE, PLOW_DOWN, CREEP, PUMP_BACK, PUMP_IN, DWELL, BACK_OUT, PLOW_UP, WAIT_PARTNER, AIM, FIRE, PARKED }

    private static class Step {
        final String name; final Job job; final Flower flower; final boolean preloads;
        Pose spot;   // shots after a pickup get theirs when the step starts
        Step(String name, Job job, Flower flower, Pose spot, boolean preloads) {
            this.name = name; this.job = job; this.flower = flower; this.spot = spot; this.preloads = preloads;
        }
    }

    /** Which cell is up and how many more balls tip it. */
    private static class Hive {
        Cell up; int toTip; int tips;
        Hive(Cell up, int toTip, int tips) { this.up = up; this.toTip = Math.max(1, toTip); this.tips = tips; }
        Hive copy() { return new Hive(up, toTip, tips); }
        boolean add(int balls) {
            boolean tipped = false;
            while (balls >= toTip) {
                balls -= toTip;
                up = other(up);
                tips++;
                toTip = Math.max(1, NEXT_TIP_BALLS);
                tipped = true;
            }
            toTip -= balls;
            return tipped;
        }
    }

    private static Cell other(Cell c) { return c == Cell.AUDIENCE ? Cell.FAR : Cell.AUDIENCE; }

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

    // ---------- settings from the menu ----------
    private Alliance alliance = Alliance.RED;
    private StartSpot start = StartSpot.AUDIENCE_WALL;
    private Scenario scenario = Scenario.NOTHING;
    private Plan plan = Plan.EVERYTHING;
    private Shots partnerShots = Shots.NO;
    private Area partnerArea = Area.NONE;
    private ParkEnd parkEnd = ParkEnd.NEAREST;
    private boolean partnerFirst = false;
    private double partnerSec = 0;

    // ---------- run state ----------
    private Pose startPose;
    private final List<Step> route = new ArrayList<>();
    private int index = 0;
    private Phase phase = Phase.DRIVE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private boolean running = false;
    private boolean firing = false, intakeOn = false, loaded = true, firedOnTheMove = false;
    private int unjamsLogged = 0, pumpsLeft = 0;
    private Pose plowDeep = null;
    private boolean backOutPushing = false;
    private int atSpeedLoops = 0;
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private boolean warmedUp = false;
    private int volleyStartShots = 0, pickupStartGrabs = 0, scored = 0, volleys = 0;
    private double gateWait = 0;
    private boolean afterPickup = false;
    private String lastNote = "", parkReason = "";
    private final List<String> log = new ArrayList<>();

    // hive
    private Hive hive = new Hive(Cell.AUDIENCE, FIRST_TIP_BALLS, 0);
    private String hiveSource = "guess";
    private Cell upByHand = null;
    private Cell upAtStart = null;
    private Cell guessedTipFrom = null;
    private boolean preloadTipLocked = false;   // camera can't undo the preload tip until it agrees once
    private final ElapsedTime guessTimer = new ElapsedTime();
    private Cell upAtVolleyStart = null;
    private int toTipAtVolleyStart = 0;
    private boolean tipPause = false, tipPauseUsed = false;
    private double pausedSec = 0;
    private final ElapsedTime tipPauseTimer = new ElapsedTime();
    private final List<String> forecast = new ArrayList<>();
    private double forecastSec = 0;
    private int forecastTips = 0;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Prompter prompter = new Prompter(this);
        prompter.prompt("alliance", new OptionPrompt<>("Our alliance color", Alliance.RED, Alliance.BLUE))
                .prompt("start", () -> new OptionPrompt<>("Where is the robot sitting?",
                        startChoices(prompter.getOrDefault("alliance", Alliance.RED))))
                .prompt("scenario", () -> PARTNER_OPTIONS
                        ? new OptionPrompt<>("What does our partner's auto do?",
                                scenarioChoices(prompter.getOrDefault("alliance", Alliance.RED))) : null)
                .prompt("plan", () -> !PARTNER_OPTIONS || isCustom(prompter)
                        ? new OptionPrompt<>("What should it do?", Plan.class) : null)
                .prompt("shots", () -> isCustom(prompter)
                        ? new OptionPrompt<>("Does our partner shoot into our hive?", Shots.class) : null)
                .prompt("area", () -> isCustom(prompter)
                        ? new OptionPrompt<>("Does our partner drive on our side? If yes, which end? We stay out of it",
                                areaChoices(prompter.getOrDefault("alliance", Alliance.RED))) : null)
                .prompt("partnerSec", () -> waitsForPartner(prompter)
                        ? new ValuePrompt<>("Longest to wait for their tip (seconds)", Integer.class, 1, 25, 10, 1) : null)
                .prompt("delay", new ValuePrompt<>("Wait before moving (seconds)", Integer.class, 0, 15, 0, 1))
                .prompt("park", () -> new OptionPrompt<>("Which end of our loading zone do we park in?",
                        parkChoices(prompter.getOrDefault("alliance", Alliance.RED))))
                .showSummary();
        while (opModeInInit() && !prompter.isCompleted()) prompter.run();
        readMenu(prompter);
        int delaySec = prompter.getOrDefault("delay", 0);
        // The menu's button presses would still count below (a B there would switch to red).
        for (Gamepad g : new Gamepad[]{gamepad1, gamepad2}) {
            g.xWasPressed(); g.bWasPressed(); g.aWasPressed(); g.yWasPressed();
            g.dpadUpWasPressed(); g.dpadDownWasPressed(); g.dpadLeftWasPressed();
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
        shooter.setDirectGate(true);
        shooter.setPauseBetweenBalls(false);
        shooter.setHoldFeedSpeed(true);
        shooter.setStageFeederRpm(INTAKE_FEEDER_RPM);
        counter = new BallCounter();
        tracker = new HiveTracker(hardwareMap, alliance);
        BallFinder finder = new BallFinder(hardwareMap, tracker.getLimelight());
        finder.setHiveTiltDownDeg(CAMERA_DOWN_DEG);
        tracker.setCameraPitchDeg(HiveTracker.CAMERA_PITCH_DEG - CAMERA_DOWN_DEG);
        turret = new Turret(hardwareMap, "axon");
        light = new IndicatorLight(hardwareMap, "light");
        plow = new Plow(hardwareMap);
        motion = new RobotMotion(hardwareMap, follower);
        solver = new ShotSolver(new ShotTable());
        setUp(alliance);

        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (gamepad1.xWasPressed() && alliance != Alliance.BLUE) setUp(Alliance.BLUE);
            if (gamepad1.bWasPressed() && alliance != Alliance.RED) setUp(Alliance.RED);
            if (gamepad1.dpadUpWasPressed()) upByHand = Cell.FAR;
            if (gamepad1.dpadDownWasPressed()) upByHand = Cell.AUDIENCE;
            if (gamepad1.dpadLeftWasPressed()) upByHand = null;
            follower.update();
            tracker.update();
            readHiveInInit();
            makeForecast(delaySec);
            showInit(finder);
        }
        if (isStopRequested()) return;

        follower.setPose(startPose);
        clock.reset();
        running = true;
        shooter.setSpinning(true);
        note(alliance + ", " + startName() + (PARTNER_OPTIONS ? ", " + scenarioName() : "") + ", " + plan + ". Placed: " + placement()
                + ". First drive: " + firstDrive());
        note(String.format(Locale.US, "hive: %s up (%s), %d to tip", cellName(hive.up), hiveSource, hive.toTip));
        for (String line : forecast) log.add("        plan " + line);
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
                    // still backing out of a flower: park right after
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

    // ================= menu =================

    private static boolean isCustom(Prompter p) {
        if (!PARTNER_OPTIONS) return false;
        Choice<Scenario> c = p.getOrDefault("scenario", null);
        return c != null && c.value == Scenario.CUSTOM;
    }

    private static boolean waitsForPartner(Prompter p) {
        if (!PARTNER_OPTIONS) return false;
        Choice<Scenario> c = p.getOrDefault("scenario", null);
        if (c == null) return false;
        if (c.value == Scenario.SHOOTS_FIRST) return true;
        return c.value == Scenario.CUSTOM && p.getOrDefault("shots", Shots.NO) == Shots.BEFORE_US;
    }

    private void readMenu(Prompter p) {
        alliance = p.getOrDefault("alliance", Alliance.RED);
        Choice<StartSpot> s = p.getOrDefault("start", null);
        start = s == null ? StartSpot.AUDIENCE_WALL : s.value;
        Choice<Scenario> sc = p.getOrDefault("scenario", null);
        scenario = !PARTNER_OPTIONS || sc == null ? Scenario.NOTHING : sc.value;
        Choice<ParkEnd> pk = p.getOrDefault("park", null);
        parkEnd = pk == null ? ParkEnd.NEAREST : pk.value;

        plan = Plan.EVERYTHING;
        partnerArea = Area.NONE;
        switch (scenario) {
            case NOTHING:      partnerShots = Shots.NO; break;
            case SHOOTS_FIRST: partnerShots = Shots.BEFORE_US; break;
            case SHOOTS_TOO:   partnerShots = Shots.WITH_US; break;
            case GARDEN_END:   partnerShots = Shots.WITH_US; partnerArea = Area.GARDEN_END; break;
            case FLOWER_END:   partnerShots = Shots.WITH_US; partnerArea = Area.FLOWER_END; break;
            case EVERYWHERE:   partnerShots = Shots.WITH_US; plan = Plan.PRELOADS; break;
            default:
                plan = p.getOrDefault("plan", Plan.EVERYTHING);
                partnerShots = p.getOrDefault("shots", Shots.NO);
                Choice<Area> a = p.getOrDefault("area", null);
                partnerArea = a == null ? Area.NONE : a.value;
        }
        if (!PARTNER_OPTIONS) plan = p.getOrDefault("plan", Plan.EVERYTHING);
        partnerFirst = partnerShots == Shots.BEFORE_US;
        partnerSec = partnerFirst ? p.getOrDefault("partnerSec", 10) : 0;
    }

    private String startName() { return startChoices(alliance)[start == StartSpot.AUDIENCE_WALL ? 0 : 1].label; }

    private String scenarioName() {
        for (Choice<Scenario> c : scenarioChoices(alliance)) if (c.value == scenario) return c.label;
        return scenario.toString();
    }

    // ================= INIT screen =================

    private void showInit(BallFinder finder) {
        telemetry.addLine("CycleAuto is ready. Point the turret straight forward, load 4.");
        telemetry.addData("Alliance", "%s (X blue, B red)", alliance);
        telemetry.addData("Start", startName());
        telemetry.addData("Place it", placement());
        telemetry.addData("First drive", firstDrive());
        telemetry.addData("Plan", plan);
        if (PARTNER_OPTIONS) {
            telemetry.addData("Partner", scenarioName());
            telemetry.addData("Their shots", shotsLine());
            telemetry.addData("Their area", areaLine());
            if (inPartnerEnd(startPose)) telemetry.addLine("HEADS UP: we start in our partner's end. They should start at the other wall.");
        }
        telemetry.addData("Park", parkLine());
        telemetry.addData("Hive now", "%s up (%s), %d balls tip it", cellName(hive.up), hiveSource, hive.toTip);
        telemetry.addLine("   Wrong? Dpad up: back cell up. Dpad down: crowd-side up. Dpad left: camera decides");
        telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED, aiming by odometry only"
                : tracker.hasTarget() ? "sees our hive"
                : tracker.seesOtherHive() ? "sees the OTHER alliance's hive. Wrong alliance? X blue, B red"
                : "can't see our hive");
        if (!finder.hasTilt()) telemetry.addData("Camera tilt", "can't tilt: " + finder.tiltStatus());
        if (!turret.hasEncoder()) telemetry.addLine("Turret NOT SET UP, run TurretServoTune. It stays still.");
        if (!light.isConnected()) telemetry.addLine("No \"light\" servo in the config, so the light is off.");
        if (!plow.isConnected()) telemetry.addLine("No \"plow\" servo in the config, flowers are picked up without it.");
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US, "Plan if every ball goes in: about %.0f s, %d tips (park timer trims it)",
                forecastSec, forecastTips));
        for (int n = 0; n < forecast.size() && n < 16; n++) telemetry.addLine(forecast.get(n));
        telemetry.update();
    }

    private String shotsLine() {
        switch (partnerShots) {
            case BEFORE_US: return String.format(Locale.US, "first. We wait up to %.0f s for the tip, then shoot the new up cell", partnerSec);
            case WITH_US: return "maybe while we shoot. The camera keeps track of the tips";
            default: return "none in our hive";
        }
    }

    private String areaLine() {
        if (partnerArea == Area.NONE) return "stays off our side, we go everywhere";
        List<String> skip = new ArrayList<>();
        if (inPartnerEnd(pickupSpot(Flower.GARDEN))) skip.add("garden");
        if (inPartnerEnd(pickupSpot(Flower.ALLIANCE_WALL))) skip.add("wall flower");
        if (inPartnerEnd(pickupSpot(Flower.SCORING_SIDE))) skip.add("far flower");
        String end = partnerArea == Area.GARDEN_END ? "garden end (" + gardenWall(alliance) + ")"
                : "far flower end (" + flowerWall(alliance) + ")";
        return "the " + end + ". We skip the " + String.join(" and the ", skip) + " and shoot from the other end";
    }

    private String parkLine() {
        if (parkEnd == ParkEnd.MIDDLE) return "loading zone, end toward the middle of the field";
        if (parkEnd == ParkEnd.CORNER) return "loading zone, corner end by the " + flowerWall(alliance);
        return "loading zone, whichever end is closer when we get there";
    }

    /** Walks the route as if every ball goes in, for the INIT screen and the log. */
    private void makeForecast(int delaySec) {
        forecast.clear();
        Hive h = hive.copy();
        Pose at = startPose;
        double t = delaySec + (partnerFirst ? partnerSec : 0);
        if (partnerFirst && h.add(ballsIn(PARTNER_PRELOADS))) {
            forecast.add("0. partner's preloads tip it, " + cellName(h.up) + " up for us");
        }
        int n = 1;
        for (Step s : route) {
            String line;
            if (s.job == Job.PICKUP) {
                Pose approach = approachFor(s.flower);
                t += drive.estimateSec(at, approach) + drive.estimateSec(approach, s.spot)
                        + PICKUP_DWELL_SEC + plowExtraSec(s.flower) + pumpSec(s.flower);
                at = s.spot;
                line = s.name;
            } else if (s.job == Job.SHOOT) {
                Pose spot = s.flower != null ? shootSpot(s.flower, h.up)
                        : s.preloads && preloadsTooFar(at, h.up) ? spotBy(h.up) : null;
                String where = spot == null ? "from the start" : "from the " + spotName(spot);
                if (spot != null) { t += drive.estimateSec(at, spot); at = spot; }
                t += SHOOT_EST_SEC;
                Cell target = h.up;
                boolean tipped = h.add(ballsIn(BallCounter.CAPACITY));
                line = String.format(Locale.US, "%s %s at the %s, %s", s.preloads ? "shoot the preloads" : "shoot",
                        where, cellName(target), tipped ? "TIPS it (" + cellName(h.up) + " up next)" : h.toTip + " more to tip");
            } else {
                t += parkCost(at);
                line = "park";
            }
            forecast.add(n++ + ". " + line);
        }
        if (partnerShots == Shots.WITH_US) forecast.add("Partner's shots can tip it sooner. The camera keeps the count right.");
        forecastSec = t;
        forecastTips = h.tips;
    }

    // ================= hive =================

    private static int ballsIn(int shots) { return (int) Math.round(shots * HIT_RATE); }

    private void readHiveInInit() {
        Cell up;
        if (upByHand != null) { up = upByHand; hiveSource = "set by hand"; }
        else if (tracker.isTipConfirmed() && tracker.getUpCell() != null) { up = tracker.getUpCell(); hiveSource = "camera"; }
        else if (tracker.getUpCell() != null) { up = tracker.getUpCell(); hiveSource = "field setup guide, camera can't tell yet"; }
        else { up = Cell.AUDIENCE; hiveSource = "a guess, camera can't tell yet"; }
        if (up != hive.up) {
            hive = new Hive(up, FIRST_TIP_BALLS, 0);
            aimTurretAt(up);
        }
    }

    /** The camera wins over our count, but only once its reading is newer than our last guess. */
    private void followCamera() {
        if (!tracker.isTipConfirmed() || tracker.isTipUnsettled()) return;
        Cell seen = tracker.getUpCell();
        if (seen == null) return;
        if (seen == hive.up) { guessedTipFrom = null; preloadTipLocked = false; hiveSource = "camera"; return; }
        if (preloadTipLocked) return;
        if (guessedTipFrom != null && guessTimer.seconds() < HiveTracker.TIP_STALE_SEC + 0.2) return;
        if (guessedTipFrom != null && seen == guessedTipFrom) {
            hive.tips = Math.max(0, hive.tips - 1);
            hive.toTip = 2;
            note("camera: it didn't tip, " + cellName(seen) + " still up. Some shots missed");
        } else {
            hive.tips++;
            hive.toTip = Math.max(1, NEXT_TIP_BALLS);
            note("camera: hive tipped, " + cellName(seen) + " up now" + (firing ? "" : " (our partner's balls?)"));
        }
        hive.up = seen;
        hiveSource = "camera";
        guessedTipFrom = null;
        aimTurretAt(seen);
    }

    private void countVolley(int shot) {
        int in = ballsIn(shot);
        boolean preloads = !afterPickup && PRELOADS_ALWAYS_TIP && hive.up == upAtVolleyStart;
        if (preloads && in < hive.toTip) {
            note(String.format(Locale.US, "preloads: counted %d in, counting it as a tip anyway", in));
            in = hive.toTip;
        }
        if (hive.up != upAtVolleyStart) {
            hive.toTip = Math.max(1, NEXT_TIP_BALLS - Math.max(0, in - toTipAtVolleyStart));
        } else if (hive.add(in)) {
            guessedTipFrom = upAtVolleyStart;
            guessTimer.reset();
            preloadTipLocked = preloads;
            hiveSource = preloads ? "preloads tip it" : "our count";
            note("our count says that tipped it, " + cellName(hive.up) + " up now");
        }
        aimTurretAt(hive.up);
    }

    private void aimTurretAt(Cell c) {
        double[] p = map.cellPosition(c);
        turret.setHiveFieldPosition(p[0], p[1]);
    }

    private static String cellName(Cell c) { return c == Cell.AUDIENCE ? "crowd-side cell" : "back cell"; }

    // ================= route =================

    private void setUp(Alliance a) {
        alliance = a;
        PoseStorage.alliance = a;
        map = new FieldMap(a);
        drive = new AutoDrive(follower);
        drive.addObstacle(map.frameZone());
        drive.setMaxPower(DRIVE_POWER);
        tracker.setAlliance(a);
        startPose = map.start(start);
        follower.setPose(startPose);
        hive = new Hive(Cell.AUDIENCE, FIRST_TIP_BALLS, 0);
        readHiveInInit();
        aimTurretAt(hive.up);
        buildRoute();
    }

    private void buildRoute() {
        route.clear();
        route.add(new Step("shoot the preloads", Job.SHOOT, null, null, true));
        boolean flowersFirst = map.redEquivalent(start) == StartSpot.FAR_WALL;
        boolean flowers = plan == Plan.ONCE || plan == Plan.EVERYTHING;
        if (!flowersFirst && plan != Plan.PRELOADS) addTrip(Flower.GARDEN);
        if (flowers) { addTrip(Flower.SCORING_SIDE); addTrip(Flower.ALLIANCE_WALL); }
        if (flowersFirst && plan != Plan.PRELOADS) addTrip(Flower.GARDEN);
        if (plan == Plan.EVERYTHING) {
            for (int k = 0; k < EXTRA_ROUNDS; k++) { addTrip(Flower.SCORING_SIDE); addTrip(Flower.ALLIANCE_WALL); }
        }
        route.add(new Step("park", Job.PARK, null, null, false));
    }

    private void addTrip(Flower f) {
        if (inPartnerEnd(pickupSpot(f))) return;
        String name = f == Flower.GARDEN ? "garden" : f == Flower.ALLIANCE_WALL ? "wall flower" : "far flower";
        route.add(new Step("pick up at the " + name, Job.PICKUP, f, pickupSpot(f), false));
        route.add(new Step("shoot after the " + name, Job.SHOOT, f, null, false));
    }

    private Pose pickupSpot(Flower f) {
        if (f == Flower.GARDEN) {
            Pose g = map.pose(GARDEN_PICKUP);
            if (!plowAt(f)) return g;
            return ahead(g, -GARDEN_PLOW_STOP_SHORT_IN);   // plow down: stop short of the wall
        }
        Pose p = map.flower(f);
        return f == Flower.SCORING_SIDE ? ahead(p, FAR_FLOWER_DEEPER_IN) : p;
    }

    private static Pose ahead(Pose p, double in) {
        return new Pose(p.x() + in * Math.cos(p.heading()), p.y() + in * Math.sin(p.heading()), p.heading());
    }

    private Pose approachFor(Flower f) {
        if (f == Flower.GARDEN) return map.pose(plowAt(f) ? GARDEN_PLOW_DOWN_AT : GARDEN_TURN);
        return map.flowerApproach(f);
    }

    /** Red's garden end is y under 72. Blue is red turned around, so we flip y first. */
    private boolean inPartnerEnd(Pose p) {
        if (partnerArea == Area.NONE) return false;
        double redY = alliance == Alliance.BLUE ? 144 - p.y() : p.y();
        return (redY < 72) == (partnerArea == Area.GARDEN_END);
    }

    private Pose crowdSpot() { return shootSpotAt(SHOOT_BY_CROWD_CELL); }
    private Pose backSpot() { return shootSpotAt(SHOOT_BY_BACK_CELL); }

    /** The shooting spot next to cell c (works for blue too, since it measures). */
    private Pose spotBy(Cell c) {
        double[] cell = map.cellPosition(c);
        Pose a = crowdSpot(), b = backSpot();
        return distance(a, cell) <= distance(b, cell) ? a : b;
    }

    private Pose otherSpot(Pose spot) {
        Pose a = crowdSpot(), b = backSpot();
        return spot.distance(a) < 1 ? b : a;
    }

    private Pose shootSpot(Flower after, Cell up) {
        Pose spot = SHOOT_BY_UP_CELL ? spotBy(up)
                : shootSpotAt(after == Flower.ALLIANCE_WALL ? SHOOT_BY_CROWD_CELL : SHOOT_BY_BACK_CELL);
        return inPartnerEnd(spot) ? otherSpot(spot) : spot;
    }

    private String spotName(Pose spot) {
        double[] a = map.cellPosition(Cell.AUDIENCE), f = map.cellPosition(Cell.FAR);
        return "spot by the " + cellName(distance(spot, a) <= distance(spot, f) ? Cell.AUDIENCE : Cell.FAR);
    }

    private Pose shootSpotAt(double[] xy) {
        double hx = FieldMap.HIVE_FACE_X, hy = (FieldMap.AUDIENCE_CELL[1] + FieldMap.FAR_CELL[1]) / 2;
        double deg = Math.toDegrees(Math.atan2(hy - xy[1], hx - xy[0]));
        return map.pose(new double[]{xy[0], xy[1], deg});
    }

    private boolean preloadsTooFar(Pose from, Cell up) {
        return SHOOT_BY_UP_CELL && distance(from, map.cellPosition(up)) > PRELOADS_MAX_IN && !inPartnerEnd(spotBy(up));
    }

    private static double distance(Pose p, double[] xy) { return Math.hypot(xy[0] - p.x(), xy[1] - p.y()); }

    private Pose parkFrom(Pose p) {
        Pose a = map.pose(PARK_MIDDLE_END), b = map.pose(PARK_CORNER_END);
        if (parkEnd == ParkEnd.MIDDLE) return a;
        if (parkEnd == ParkEnd.CORNER) return b;
        return p.distance(a) <= p.distance(b) ? a : b;
    }

    private Step current() { return route.get(Math.min(index, route.size() - 1)); }

    private Pose nextShootSpot(int i) {
        for (int k = i + 1; k < route.size(); k++) {
            Step s = route.get(k);
            if (s.job == Job.SHOOT) return s.flower == null ? null : shootSpot(s.flower, hive.up);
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
            double t = drive.estimateSec(from, approach) + drive.estimateSec(approach, in)
                    + PICKUP_DWELL_SEC + plowExtraSec(s.flower) + pumpSec(s.flower);
            Pose shot = nextShootSpot(i);
            return shot == null ? t + parkCost(in) : t + drive.estimateSec(in, shot) + SHOOT_EST_SEC + parkCost(shot);
        }
        return parkCost(from);
    }

    private double partnerWait(int i) {
        return partnerFirst && i == 0 && volleys == 0 ? Math.max(0, partnerSec - clock.seconds()) : 0;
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
        // Skip shots with nothing to shoot, and anything that leaves no time to park.
        while (s.job != Job.PARK) {
            if (s.job == Job.SHOOT && !loaded) { index++; s = current(); continue; }
            if (s.job == Job.SHOOT && s.flower != null) s.spot = shootSpot(s.flower, hive.up);
            double need = stepCost(index, here) + PARK_MARGIN_SEC;
            if (need <= timeLeft()) break;
            note(String.format(Locale.US, "skipping '%s' (needs %.1f s, %.1f left)", s.name, need, timeLeft()));
            boolean shootHere = loaded && SHOOT_EST_SEC + parkCost(here) + PARK_MARGIN_SEC <= timeLeft();
            index = route.size() - 1;
            if (shootHere) route.add(index, new Step("shoot from here before parking", Job.SHOOT, null, null, false));
            parkReason = "out of time for the next step";
            s = current();
        }

        phaseTimer.reset();
        firedOnTheMove = false;
        turret.setForwardWhenLost(s.job != Job.SHOOT);
        if (s.job != Job.PICKUP) plow.up();
        switch (s.job) {
            case SHOOT:
                if (s.spot != null) {
                    if (s.flower != null) note(s.name + ": " + spotName(s.spot) + ", " + cellName(hive.up) + " up");
                    drive.goTo(s.spot, DRIVE_POWER, false);
                    phase = Phase.DRIVE;
                } else if (s.preloads && partnerFirst && volleys == 0) {
                    drive.holdHere();
                    upAtStart = tracker.isTipConfirmed() ? tracker.getUpCell() : null;
                    note("waiting for the hive to tip, " + (upAtStart == null ? "up cell not seen yet" : cellName(upAtStart) + " up"));
                    phase = Phase.WAIT_PARTNER;
                } else {
                    shootHereOrMoveCloser(s);
                }
                break;
            case PICKUP:
                intakeOn = true;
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

    /** Preloads: if the up cell is across the field, drive to its spot first. */
    private void shootHereOrMoveCloser(Step s) {
        if (s.preloads && preloadsTooFar(follower.pose(), hive.up)) {
            s.spot = spotBy(hive.up);
            note(String.format(Locale.US, "%s is %.0f in away, driving to the %s for the preloads", cellName(hive.up),
                    distance(follower.pose(), map.cellPosition(hive.up)), spotName(s.spot)));
            drive.goTo(s.spot, DRIVE_POWER, false);
            phase = Phase.DRIVE;
            return;
        }
        drive.holdHere();
        phaseTimer.reset();
        phase = Phase.AIM;
    }

    private void startBackOut(Step s) {
        plowDeep = follower.pose();
        backOutPushing = false;
        drive.goTo(backOutTarget(s), Plow.BACK_OUT_POWER, false);
        phaseTimer.reset();
        phase = Phase.BACK_OUT;
    }

    private void startPumpBack(Step s) {
        Pose in = s.spot, out = approachFor(s.flower);
        double dx = out.x() - in.x(), dy = out.y() - in.y(), len = Math.hypot(dx, dy);
        Pose back = len < 1e-6 ? in
                : new Pose(in.x() + dx / len * PUMP_BACK_IN, in.y() + dy / len * PUMP_BACK_IN, in.heading());
        drive.goTo(back, creepPower(s.flower), false);
        phaseTimer.reset();
        phase = Phase.PUMP_BACK;
    }

    private static boolean plowAt(Flower f) { return f == Flower.GARDEN ? GARDEN_PLOW : Plow.usedAt(f); }

    private static double plowExtraSec(Flower f) {
        if (!plowAt(f)) return 0;
        return 2 * Plow.FOLD_SEC + 1.0 + (f == Flower.GARDEN ? 1.5 : 0);
    }

    private double creepPower(Flower f) {
        if (!plowAt(f)) return INTAKE_POWER;
        return f == Flower.GARDEN ? GARDEN_CREEP_POWER : Plow.CREEP_POWER;
    }

    private static double creepMaxSec(Flower f) { return f == Flower.GARDEN && plowAt(f) ? GARDEN_CREEP_MAX_SEC : CREEP_MAX_SEC; }

    private static int pumpsAt(Flower f) {
        if (f != Flower.GARDEN) return FLOWER_PUMPS;
        return plowAt(f) ? GARDEN_PUMPS : 0;
    }

    private static double pumpSec(Flower f) { return pumpsAt(f) * 2 * PUMP_MAX_SEC * 0.75; }

    private Pose backOutTarget(Step s) {
        if (s.flower == Flower.GARDEN) {
            Pose o = approachFor(Flower.GARDEN);
            return new Pose(o.x(), o.y(), s.spot.heading());
        }
        return Plow.backOutTarget(plowDeep, s.spot.heading());
    }

    private double foldAfterIn(Step s) {
        // Garden: fold back where the plow came down (it fit there going in), not a fixed 12 in.
        if (s.flower == Flower.GARDEN) return Math.max(1, plowDeep.distance(backOutTarget(s)) - 2);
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
        upAtVolleyStart = hive.up;
        toTipAtVolleyStart = hive.toTip;
        tipPause = tipPauseUsed = false;
        pausedSec = 0;
        phaseTimer.reset();
        phase = Phase.FIRE;
        note("firing" + how + ", " + shotInfo());
    }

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
                    if (s.flower != null && !there && drive.distanceToTarget() > SWITCH_SPOT_MIN_IN) {
                        Pose better = shootSpot(s.flower, hive.up);
                        if (better.distance(s.spot) > 1) {
                            s.spot = better;
                            note("hive changed on the way, going to the " + spotName(better) + " instead");
                            drive.goTo(better, DRIVE_POWER, false);
                            break;
                        }
                    }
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
                    drive.goTo(s.spot, creepPower(s.flower), false);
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
            case PUMP_BACK:
                if (drive.arrived() || stuck || phaseTimer.seconds() > PUMP_MAX_SEC) {
                    drive.goTo(s.spot, creepPower(s.flower), false);
                    phaseTimer.reset();
                    phase = Phase.PUMP_IN;
                }
                break;
            case PUMP_IN:
                if (drive.arrived() || stuck || phaseTimer.seconds() > PUMP_MAX_SEC) {
                    pumpsLeft--;
                    phaseTimer.reset();
                    if (pumpsLeft > 0) startPumpBack(s);
                    else { drive.holdHere(); phase = Phase.DWELL; }
                }
                break;
            case DWELL:
                if (phaseTimer.seconds() > PICKUP_DWELL_SEC || (TRUST_GRAB_COUNT && counter.isFull())) {
                    loaded = true;   // shoot after every pickup, the grab count can miss
                    note(s.name + ": counted " + (counter.grabsTotal() - pickupStartGrabs) + " in");
                    if (plow.isDown()) startBackOut(s);
                    else nextStep();
                }
                break;
            case BACK_OUT: {
                // Fold the plow only once it's really out. Slowing down is the plow dragging, still in.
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
                    backOutPushing = true;
                    note(String.format(Locale.US, "plow dragging %.0f in out, backing out harder", backed));
                    drive.goTo(backOutTarget(s), Plow.BACK_OUT_PUSH_POWER, false);
                }
                break;
            }
            case PLOW_UP:
                if (plow.isSettled()) nextStep();
                break;
            case WAIT_PARTNER: {
                Cell up = tracker.isTipConfirmed() ? tracker.getUpCell() : null;
                if (upAtStart == null && up != null) upAtStart = up;
                if (upAtStart != null && up != null && up != upAtStart) {
                    note("hive tipped, " + cellName(up) + " up now, shooting");
                    if (hive.up != up) {
                        hive.toTip = Math.max(1, NEXT_TIP_BALLS - Math.max(0, ballsIn(PARTNER_PRELOADS) - hive.toTip));
                        hive.up = up;
                        hive.tips++;
                        hiveSource = "camera";
                        aimTurretAt(up);
                    }
                    shootHereOrMoveCloser(s);
                } else if (clock.seconds() >= partnerSec) {
                    note(String.format(Locale.US, "no tip seen in %.0f s, shooting anyway", partnerSec));
                    shootHereOrMoveCloser(s);
                }
                break;
            }
            case AIM:
                if (warmedUp) {
                    startVolley(aimOk() ? "" : tracker.hasTarget() ? " (" + whyNotAimed() + ")" : " on the odometry aim (no camera lock)");
                } else if (phaseTimer.seconds() > SPIN_UP_MAX_SEC) {
                    startVolley(String.format(Locale.US, " with the launcher only at %.0f of %.0f RPM",
                            shooter.getLauncherRpm(), shooter.getTargetRpm()));
                }
                break;
            case FIRE:
                fire(s);
                break;
            case PARKED:
                break;
        }
    }

    private void fire(Step s) {
        int shot = counter.shotsTotal() - volleyStartShots;
        boolean gateOpen = phaseTimer.seconds() >= gateWait;
        // The hive tipping mid-volley: hold the balls until it settles and the launcher is at the new cell's speed.
        if (gateOpen && !tipPauseUsed && (tracker.isTipUnsettled() || hive.up != upAtVolleyStart)) {
            tipPause = tipPauseUsed = true;
            tipPauseTimer.reset();
            note("hive tipping mid-volley, holding the balls until it settles");
        }
        if (tipPause) {
            counter.resetShotTimer();
            boolean ready = tipPauseTimer.seconds() > 0.2 && !tracker.isTipUnsettled() && shooter.isAtSpeed();
            if (!ready && tipPauseTimer.seconds() < TIP_PAUSE_MAX_SEC) return;
            tipPause = false;
            pausedSec += tipPauseTimer.seconds();
        }
        double open = phaseTimer.seconds() - gateWait - pausedSec;
        boolean minDone = open >= GATE_MIN_OPEN_SEC;
        double doneSec = afterPickup ? PICKUP_VOLLEY_DONE_SEC : VOLLEY_DONE_SEC;
        String why = null;
        if (open >= VOLLEY_MAX_SEC) why = "time limit";
        else if (minDone && END_AT_FOUR_SHOTS && shot >= BallCounter.CAPACITY) why = "4 counted";
        else if (minDone && shot > 0 && counter.secSinceShot() > doneSec) why = "no more balls";
        else if (minDone && shot == 0 && open > NO_SHOT_SEC) why = "no ball seen";
        if (why == null) return;

        firing = false;
        loaded = false;
        scored += shot;
        counter.set(0);
        countVolley(shot);
        note(String.format(Locale.US, "%s: %d out, gate open %.1f s, closed: %s%s, %s. Hive: %s up, %d to tip",
                s.name, shot, open, why, firedOnTheMove ? " (started on the move)" : "", shotInfo(),
                cellName(hive.up), hive.toTip));
        nextStep();
    }

    private String shotInfo() {
        if (SPEED_FROM_DISTANCE) return solver.describe();
        double speed = Math.hypot(motion.getRobotVxForward(), motion.getRobotVyLeft());
        String moving = speed > 3 ? String.format(Locale.US, ", robot moving %.0f in/s", speed) : "";
        if (SPEED_FROM_ODOMETRY) return String.format(Locale.US, "%.0f RPM for %.0f in to the %s%s",
                launcherRpm(), aimDistanceIn(), cellName(aimCell()), moving);
        double d = solver.getDistance();
        return String.format(Locale.US, "%.0f RPM (fixed)%s%s", LAUNCHER_RPM,
                Double.isNaN(d) ? "" : String.format(Locale.US, ", %.0f in from the hive", d), moving);
    }

    private Cell aimCell() { return tracker.getTargetCell() != null ? tracker.getTargetCell() : hive.up; }

    private double aimDistanceIn() { return distance(follower.pose(), map.cellPosition(aimCell())); }

    private double launcherRpm() {
        if (!SPEED_FROM_ODOMETRY) return LAUNCHER_RPM;
        return Range.clip(LAUNCHER_RPM + RPM_PER_IN * (aimDistanceIn() - LAUNCHER_RPM_AT_IN),
                MIN_LAUNCHER_RPM, MAX_LAUNCHER_RPM);
    }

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

    private String firstDrive() {
        for (Step st : route) {
            Pose t = st.job == Job.PICKUP ? approachFor(st.flower)
                    : st.job == Job.SHOOT && st.flower != null ? shootSpot(st.flower, hive.up)
                    : st.preloads && preloadsTooFar(startPose, hive.up) ? spotBy(hive.up)
                    : st.job == Job.PARK ? parkFrom(startPose) : null;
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

    private String whyNotAimed() {
        if (!tracker.isShotAllowed()) return tracker.shotBlockReason();
        if (turret.atRangeLimit()) return "turret at the end of its range";
        return "turret still settling";
    }

    /** Sensors, hive count, turret, launcher and shooter, once per loop. */
    private void senseAndAct() {
        follower.update();
        drive.update();
        motion.update();
        tracker.update();
        if (running) followCamera();
        turret.update(tracker, motion, 0);
        double tableRpm = solver.update(tracker, turret, motion);
        shooter.setTargetRpm(SPEED_FROM_DISTANCE ? tableRpm : launcherRpm());
        boolean parked = phase == Phase.PARKED;
        shooter.setSpinning(!parked);
        boolean waitingToShoot = phase == Phase.AIM || phase == Phase.WAIT_PARTNER || phase == Phase.FIRE;
        shooter.setIntaking(intakeOn && !parked && !waitingToShoot);
        shooter.setFeeding(firing && !tipPause && (phase != Phase.FIRE || phaseTimer.seconds() >= gateWait));
        shooter.update();
        atSpeedLoops = shooter.isAtSpeed() ? atSpeedLoops + 1 : 0;
        if (atSpeedLoops == 1) atSpeedTimer.reset();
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
        PoseStorage.save(follower.pose(), turret.getAngleDeg());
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
            case FIRE: doing = tipPause ? "hive tipping, holding the balls"
                    : String.format(Locale.US, "shooting, %d out", counter.shotsTotal() - volleyStartShots); break;
            default: doing = "parked, done"; break;
        }
        telemetry.addData("Doing", doing);
        telemetry.addData("Step", phase == Phase.PARKED ? "done" : String.format(Locale.US, "%d of %d: %s", index + 1, route.size(), s.name));
        telemetry.addData("Time left", "%.1f s (park takes %.1f)", timeLeft(), parkCost(follower.pose()));
        telemetry.addData("Hive", "%s up (%s), about %d more to tip, %d tips so far", cellName(hive.up), hiveSource, hive.toTip, hive.tips);
        telemetry.addData("Shot out", "%d this auto", scored);
        if (!lastNote.isEmpty()) telemetry.addData("Last", lastNote);
        telemetry.addLine();
        telemetry.addData("Shot", shotInfo());
        telemetry.addData("Launcher", "%.0f of %.0f RPM%s", shooter.getLauncherRpm(), shooter.getTargetRpm(), warmedUp ? ", ready" : "");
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
            StringBuilder sb = new StringBuilder("CycleAuto, " + scored + " shots counted, " + hive.tips + " tips\n");
            for (String line : log) sb.append(line).append('\n');
            File f = new File(AppUtil.ROBOT_DATA_DIR, "cycle_auto_log.txt");
            //noinspection ResultOfMethodCallIgnored
            f.getParentFile().mkdirs();
            ReadWriteFile.writeFile(f, sb.toString());
        } catch (Exception ignored) {
        }
    }
}
