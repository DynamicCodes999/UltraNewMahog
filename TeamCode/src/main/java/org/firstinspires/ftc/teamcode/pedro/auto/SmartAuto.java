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
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.Flower;
import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.IfFlowerEmpty;
import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.IfHiveTips;
import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.IfShotBlocked;
import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.PreloadShot;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.RobotMotion;
import org.firstinspires.ftc.teamcode.pedro.subsystems.ShotSolver;
import org.firstinspires.ftc.teamcode.pedro.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Cell;

import java.io.File;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * ONE auto for every match. Set it up in INIT with the menu, after talking to the partner.
 *
 * It does not play back a fixed list of moves. ~100 times a second it looks at the robot and the
 * field (position, time left, balls, hive tags, which cell is up, stuck or not) and decides.
 *
 *   DELAY -> SHOOT preloads -> [ DRIVE_TO_FLOWER -> INTAKE -> DRIVE_TO_SHOOT -> SHOOT ] x trips -> PARK
 *
 * Always true, from any step:
 *   - Time left <= drive time to park + margin  ->  stop and PARK.
 *   - Before each new trip: is there time for flower + shoot + park? If not, PARK now.
 *   - Stuck (pushing but not moving) -> back off, mark that spot as blocked, re-plan around it.
 *   - Never shoots a down cell or a tipping hive.
 *
 * Pedro NOT tuned (Constants.create() == null): it only shoots the preloads from the start spot.
 */
@Autonomous(name = "SmartAuto", group = "auto", preselectTeleOp = "TurretTrackTest")
public class SmartAuto extends LinearOpMode {

    public static double AUTO_LENGTH_SEC = 30;

    /**
     * PRETEND MODE (on for now): intake, feeder, launcher and turret stay OFF. The robot drives
     * the real paths and pretends, triggered by EVENTS, never by a timer:
     *   shoot   = the moment the robot is at the shooting spot and has stopped -> all balls fired
     *   grab    = the moment the robot reaches the flower -> takes what the flower has
     *             (each flower starts with PRETEND_BALLS_PER_FLOWER, so a 2nd visit finds it empty)
     *   tip     = right after the volley chosen in the menu (or a REAL tip seen by the camera)
     * Set false when the mechanisms are ready.
     */
    public static boolean PRETEND_MECHANISMS = true;
    public static int PRETEND_BALLS_PER_FLOWER = 4;   // flowers AND the garden start with 4 (manual 10.3.1)
    /** REALISTIC pretend tip: it takes 8 pollen in the up cell to tip the hive, every time. */
    public static int PRETEND_FIRST_TIP_POLLEN = 8, PRETEND_NEXT_TIP_POLLEN = 8;
    /** "Stopped" = slower than this (in/s). */
    public static double PRETEND_SETTLED_SPEED = 2;

    // ---- RETRIES: don't give up after one failed attempt (like Marrow's RetryCommand idea) ----
    /** Failed grab at a flower: back out, realign, and try again this many times. */
    public static int MAX_INTAKE_RETRIES = 2;
    /** Back out this far before re-trying a grab. */
    public static double RETRY_BACK_IN = 4;
    /**
     * How each retry comes back in: {sideways inches (+ = left), turn degrees (+ = left),
     * extra reach inches}. Default = straight back in to the SAME spot, no shift, no extra
     * depth: back up RETRY_BACK_IN, then drive in again. If testing shows balls get missed
     * off to one side, try e.g. {2, 10, 0} and {-2, -10, 0}.
     */
    public static double[][] RETRY_PATTERN = {
            {0, 0, 0},
            {0, 0, 0},
    };
    /** Retries creep in a bit slower than the first try (fraction of INTAKE_POWER). */
    public static double RETRY_CREEP_SCALE = 0.8;
    /** Missed a loose ball: re-detect and chase again this many times. */
    public static int MAX_CHASE_RETRIES = 2;
    /** Jam while shooting: eject and re-try feeding this many times. */
    public static int MAX_JAM_RETRIES = 2;

    /** Ball hunting: look at the floor this long before giving up. */
    public static double SEARCH_LOOK_SEC = 1.0;
    /** Chasing a ball: give up after this long without grabbing it. */
    public static double CHASE_MAX_SEC = 2.5;

    /** Subclasses (ScrimmageAuto) override these. */
    protected boolean pretend() { return PRETEND_MECHANISMS; }
    protected boolean shortMenu() { return false; }
    protected String title() { return "SMART AUTO"; }
    /** Planning estimates (only for "is there time?", never for deciding balls). */
    public static double INTAKE_EST_SEC = 1.5;
    public static double SHOOT_EST_SEC = 1.5;
    /** Creep speed into the flower. */
    public static double INTAKE_POWER = 0.35;
    /** Turn the intake on this far before reaching the flower. */
    public static double INTAKE_EARLY_IN = 14;
    /** At the flower, no new ball for this long -> flower is out. */
    public static double FLOWER_EMPTY_SEC = 0.6;
    /** An empty flower may be refilled: try it again after this long. */
    public static double FLOWER_RETRY_SEC = 999;   // nothing refills during auto
    /** While driving to a flower, switch to another one if it's now this much faster (s). */
    public static double SWITCH_GAIN_SEC = 1.0;
    /** No driving under the hive for this long after it tips (pollen raining down, G409). */
    public static double UNDER_HIVE_AFTER_TIP_SEC = 2.0;
    /** How often the robot re-checks its choices while driving, s. */
    public static double REPLAN_EVERY_SEC = 0.2;
    /** Feeding but no shot detected for this long -> jam or already empty. */
    public static double NO_SHOT_SEC = 0.8;
    public static double JAM_EJECT_SEC = 0.3;
    /** Tags missing this long at the shooting spot -> treat the shot as blocked. */
    public static double BLOCKED_SEC = 0.35;
    /** No new camera picture for this long (or unplugged) = camera LOST: blind shots. */
    public static double CAMERA_DEAD_SEC = 1.0;
    /** Blind shot fires once the turret (or the robot) points within this of the cell. */
    public static double BLIND_AIM_TOL_DEG = 2.0;
    /** Pollen into the up cell that tips it (manual: 8 every time). Used only when blind. */
    public static int POLLEN_TO_TIP = 8;
    /** Start shooting when this close to the shooting spot (if aimed + at speed). */
    public static double SHOOT_ON_ARRIVAL_IN = 6;
    public static double BACK_OFF_IN = 5;
    public static int MAX_STUCK_PER_TARGET = 2;

    enum Step { DELAY, DRIVE_TO_SHOOT, SHOOT, JAM_CLEAR, DRIVE_TO_FLOWER, INTAKE, RETRY_INTAKE, SEARCH, CHASE, BACK_OFF, PARK, PARKED, DONE }

    // hardware / subsystems
    private Follower follower;
    private AutoDrive drive;
    private RobotMotion motion;
    private HiveTracker tracker;
    private Turret turret;
    private Shooter shooter;
    private ShotSolver solver;
    private BallCounter balls = new BallCounter();
    private BallFinder ballFinder;
    private final Map<Flower, Integer> pretendFlowerBalls = new EnumMap<>(Flower.class);
    private boolean pretendTipped = false;
    private int intakeTry = 0;          // 0 = first attempt at this flower
    private int attemptStartBalls = 0;  // balls when this attempt started
    private int chaseTries = 0;
    private int volleys = 0;
    private int pollenInUpCell = 0;
    private int pollenToTip = PRETEND_FIRST_TIP_POLLEN;
    private Pose chaseTarget = null;
    private int chaseStartBalls = 0;

    // plan
    private AutoSettings settings = new AutoSettings();
    private FieldMap map;
    private Zone partnerZone;
    /** Match clock (plain ElapsedTime: no library needed to know the time left). */
    private ElapsedTime matchClock = null;
    private Pose lockedPark = null;

    // state
    private Step step = Step.DELAY;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private String why = "starting";
    private int tripsDone = 0;
    private boolean shotIsFromTrip = false;
    private Flower currentFlower = null;
    /** Flower -> match time it was found empty. */
    private final Map<Flower, Double> emptyAt = new EnumMap<>(Flower.class);
    private final ElapsedTime replanTimer = new ElapsedTime();
    private final ElapsedTime sinceTipTimer = new ElapsedTime();
    private boolean tippedOnce = false;
    private boolean shortcutBanned = false;   // got blocked under the hive once: never again this match
    private int loggedPlan = 0;
    private Cell shootCell = Cell.AUDIENCE;
    /** Where the preloads were shot from (used by "same spot every time"). */
    private Pose homeSpot = null;
    /** The shooting spot we're driving to right now (locked when chosen). */
    private Pose shootTarget = null;
    /** Spots where the shot was blocked: never pick near them again. */
    private final List<Point> blockedShootSpots = new ArrayList<>();
    private int shotBlockedCount = 0;

    /** Smart spot picker: grid spacing (in) and how much a less-than-ideal distance "costs" (s per in). */
    public static double SPOT_GRID_IN = 6;
    public static double RANGE_PENALTY_SEC_PER_IN = 0.01;
    /** Shots from the side of the hive are riskier: each degree off straight-on costs this much. */
    public static double ANGLE_PENALTY_SEC_PER_DEG = 0.01;
    /** No shooting from within this distance of a flower / the garden (the robot would be against the wall). */
    public static double NO_SHOOT_NEAR_PICKUP_IN = 18;
    /** Never pick a spot within this distance of one where the shot was blocked. */
    public static double BLOCKED_SPOT_RADIUS_IN = 14;
    private boolean useBackupSpot = false;
    private boolean firing = false;
    private boolean forceFire = false;
    private int jamRetries = 0;

    // AprilTag position fix + camera-lost (blind) shots
    private TagPoseFix tagFix;
    private final ElapsedTime frameTimer = new ElapsedTime();
    private boolean blind = false;          // camera lost: known spot + odometry aim
    private boolean blindForcedTip = false; // we told the tracker which cell is up (a guess)
    private boolean blindHolding = false;   // no turret encoder: robot turned to aim
    private int volleyStartBalls = -1;      // balls when this volley started firing
    private int pollenSinceTip = 0;         // pollen we shot into the current up cell
    private Cell lastUpCell = null;
    private final ElapsedTime noTagTimer = new ElapsedTime();
    private final ElapsedTime noGrabTimer = new ElapsedTime();
    private boolean creepDone = false;
    private int lastGrabs = 0;
    private Step resumeStep = null;
    private Pose resumeTarget = null;
    private int stuckOnTarget = 0;
    private Pose stuckTarget = null;
    private final List<String> log = new ArrayList<>();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        try {
            follower = Constants.create(hardwareMap);
        } catch (Exception e) {
            follower = null;
        }
        boolean pedro = follower != null;
        drive = pedro ? new AutoDrive(follower) : null;
        motion = new RobotMotion(hardwareMap, follower);
        tracker = new HiveTracker(hardwareMap, settings.alliance);
        turret = new Turret(hardwareMap, "axon");
        shooter = new Shooter(hardwareMap);
        shooter.setOutputsEnabled(!pretend());
        balls = new BallCounter(hardwareMap);   // uses "ballSensor" if it's configured
        ballFinder = new BallFinder(hardwareMap, tracker.getLimelight());
        ShotTable table = new ShotTable();
        solver = new ShotSolver(table);

        Prompter prompter = new Prompter(this);
        AutoSettings.addPrompts(prompter, shortMenu());
        boolean applied = false;
        boolean menuFailed = false;

        // ================= INIT =================
        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (!menuFailed && !prompter.isCompleted()) {
                try {
                    prompter.run();
                } catch (Exception e) {
                    menuFailed = true;   // menu broke: run on the defaults, the robot still works
                }
                continue;
            }
            if (!applied) {
                try { settings = AutoSettings.from(prompter); } catch (Exception e) { settings = new AutoSettings(); }
                applyPlan(pedro);
                applied = true;
            }
            tracker.update();
            if (pedro) follower.update();

            telemetry.addLine("=== " + title() + " READY ===");
            if (pretend()) telemetry.addLine("PRETEND MODE: only the drive moves. Shots, grabs and the hive tip ("
                    + settings.pretendTip + ") are pretend.");
            if (menuFailed) telemetry.addLine("!! Menu failed: using DEFAULT settings !!");
            telemetry.addData("PLAN", settings.plan());
            telemetry.addData("Pedro", pedro ? "tuned, start pose set" : "NOT TUNED: will only shoot preloads from here");
            telemetry.addData("Camera", tracker.hasTarget()
                    ? "sees our " + settings.alliance + " hive tags"
                    : "does NOT see our hive tags (wrong alliance? not in view?)");
            telemetry.addData("Start side check", startSideCheck());
            telemetry.addData("Turret encoder", turret.hasEncoder() ? "found" : "missing (odometry aiming off)");
            telemetry.addData("Shot table", (table.isLoadedFromFile() ? "saved: " : "defaults: ") + table.describe());
            telemetry.addLine("Turret must face straight forward. Restart the OpMode to change the menu.");
            telemetry.update();
        }
        if (!applied) {               // START pressed before finishing the menu: use what we have
            try { settings = AutoSettings.from(prompter); } catch (Exception e) { settings = new AutoSettings(); }
            applyPlan(pedro);
        }
        if (isStopRequested()) return;

        // ================= RUN =================
        matchClock = new ElapsedTime();
        shooter.setSpinning(true);    // launcher spins the whole time, so shots are instant
        enter(Step.DELAY, settings.startDelaySec > 0 ? "start delay " + settings.startDelaySec + " s" : "go");

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            // ---- sense ----
            if (pedro) { follower.update(); drive.update(); }
            motion.update();
            tracker.update();
            if (pretend()) {
                turret.stop();          // turret stays off in pretend mode
            } else {
                turret.update(tracker, motion, 0);
            }
            shooter.setTargetRpm(solver.update(tracker, turret, motion));
            if (tracker.isNewFrame()) frameTimer.reset();
            if (pedro && !pretend()) updateBlind();
            if (pedro && !blind) tagFix.update(tracker, turret, follower.pose(),
                    follower.velocity().linSpeed(), Math.toDegrees(follower.velocity().omega));
            if (tracker.getUpCell() != lastUpCell) { lastUpCell = tracker.getUpCell(); pollenSinceTip = 0; }

            // ---- decide ----
            if (pedro && mustParkNow()) {
                enter(Step.PARK, String.format(Locale.US, "TIME: %.1f s left, park needs %.1f s",
                        timeLeft(), parkCost()));
            }
            if (pedro) drive.setShortcutAllowed(shortcutOk());
            runStep(pedro);
            if (pedro && drive.planCount() != loggedPlan) {   // log each new route once
                loggedPlan = drive.planCount();
                if (drive.lastUsedShortcut()) note("route: " + drive.note());
            }

            // ---- act ----
            shooter.setFeeding(firing);
            shooter.update();               // all motors stay at 0 in pretend mode
            if (!pretend()) balls.update(shooter);
            if (pedro) PoseStorage.save(follower.pose(), turret.getAngleDeg());   // teleop starts here

            if (telemetryTimer.milliseconds() > 100) {
                telemetryTimer.reset();
                showTelemetry(pedro);
            }
        }

        // ---- end: hand off to teleop, save the decision log ----
        if (pedro) PoseStorage.save(follower.pose(), turret.getAngleDeg());
        turret.stop();
        shooter.stop();
        saveLog();
    }

    /**
     * Uses the camera to double-check the start side: from the audience-side wall the AUDIENCE
     * cell's tags are closer than the FAR cell's (and the other way from the rear wall).
     */
    private String startSideCheck() {
        HiveTracker.CellView a = tracker.view(Cell.AUDIENCE), f = tracker.view(Cell.FAR);
        if (Double.isNaN(a.rangeIn) || Double.isNaN(f.rangeIn)) {
            return "camera can't see both cells (can't double-check)";
        }
        boolean looksAudience = a.rangeIn < f.rangeIn;
        boolean chose = settings.start == AutoSettings.StartSpot.AUDIENCE_WALL;
        String seen = looksAudience ? "AUDIENCE side" : "REAR side";
        return looksAudience == chose ? "OK, camera agrees: " + seen
                : "!! MISMATCH: camera thinks we're on the " + seen + " - check the START SPOT !!";
    }

    private void applyPlan(boolean pedro) {
        tracker.setAlliance(settings.alliance);
        map = new FieldMap(settings.alliance);
        double[] hive = map.hiveCenter();
        turret.setHiveFieldPosition(hive[0], hive[1]);
        partnerZone = map.partnerZone(settings.partnerSide);
        tagFix = new TagPoseFix(map);
        if (pedro) {
            drive.setBeforeDrive(this::applyTagFix);     // pose fixes only land right before a drive
            follower.setPose(map.start(settings.start));
            drive.setMaxPower(settings.speed.maxPower);
            drive.addObstacle(map.frameZone());          // frame side: solid
            drive.setShortcutZone(map.underHiveZone());  // under our hive: shortcut, only if faster
            drive.addObstacle(partnerZone);
        }
    }

    // ================= STEPS =================

    private void runStep(boolean pedro) {
        switch (step) {
            case DELAY:
                if (stepTimer.seconds() >= settings.startDelaySec) {
                    shootCell = upCell();
                    // The start spot is chosen to be a good shot: stay still and shoot the preloads.
                    if (!pedro || settings.preloadShot == PreloadShot.FROM_START)
                        enter(Step.SHOOT, "shoot preloads from the start spot (no driving)");
                    else if (smartMode()) goShoot("preloads: picking the best spot");
                    else goShoot("drive closer, then shoot preloads");
                }
                break;

            case DRIVE_TO_SHOOT:
                // Hive tipped on the way: change to the new up cell's spot
                if (tipMovesUs()) {
                    goShoot("hive tipped: " + upCell() + " is up now, switching spots");
                    break;
                }
                if (drive.isStuck()) { handleStuck(); break; }
                // "shoots while still driving": fire as soon as we're anywhere with a good shot
                if (settings.shootSpot == AutoSettings.ShootSpot.SMART_MOVING
                        && goodShotFrom(follower.pose().x(), follower.pose().y(), shootCell) && readyToFire()) {
                    enter(Step.SHOOT, "in a good shooting area: firing on the move");
                    break;
                }
                if (drive.distanceToTarget() < SHOOT_ON_ARRIVAL_IN && readyToFire()) {
                    enter(Step.SHOOT, "aimed + at speed on arrival: firing");
                } else if (drive.arrived()) {
                    enter(Step.SHOOT, "at the shooting spot");
                }
                break;

            case SHOOT:
                runShoot(pedro);
                break;

            case JAM_CLEAR:
                firing = false;
                shooter.setEjecting(true);
                if (stepTimer.seconds() > JAM_EJECT_SEC) {
                    shooter.setEjecting(false);
                    balls.resetShotTimer();
                    enter(Step.SHOOT, "jam cleared, trying again");
                }
                break;

            case DRIVE_TO_FLOWER:
                if (drive.isStuck()) { handleStuck(); break; }
                // Keep re-checking: hive tipped / time changed -> is another flower faster now?
                if (replanTimer.seconds() > REPLAN_EVERY_SEC && drive.distanceToTarget() > 18) {
                    replanTimer.reset();
                    Flower best = bestFlower();
                    if (best != null && best != currentFlower
                            && tripCost(currentFlower) - tripCost(best) > SWITCH_GAIN_SEC) {
                        String from = String.valueOf(currentFlower);
                        currentFlower = best;
                        drive.goTo(map.flowerApproach(best), settings.speed.maxPower, true);
                        note("switched " + from + " -> " + best + " (faster now, " + upCell() + " up)");
                    }
                }
                if (drive.distanceToTarget() < INTAKE_EARLY_IN) shooter.setIntaking(true);
                if (drive.arrived()) {
                    drive.goTo(map.flower(currentFlower), INTAKE_POWER);
                    attemptStartBalls = balls.balls();
                    enter(Step.INTAKE, "creeping into " + currentFlower);
                }
                break;

            case INTAKE:
                runIntake();
                break;

            case RETRY_INTAKE:
                // backed out: now realign (shift + angle) and creep in again
                shooter.setIntaking(true);
                // A ball can come in while backing out: that counts as success
                if (balls.balls() > attemptStartBalls) {
                    shotIsFromTrip = true;
                    goShoot("got a ball while backing out (" + balls.balls() + "): going to shoot");
                    break;
                }
                if (drive.isStuck()) { handleStuck(); break; }
                if (drive.arrived()) {
                    drive.goTo(retryPose(currentFlower, intakeTry), INTAKE_POWER * RETRY_CREEP_SCALE);
                    creepDone = false;
                    lastGrabs = balls.grabsTotal();
                    attemptStartBalls = balls.balls();
                    enter(Step.INTAKE, "re-creeping into " + currentFlower + " (try " + (intakeTry + 1)
                            + " of " + (MAX_INTAKE_RETRIES + 1) + ")");
                }
                break;

            case SEARCH:
                runSearch(pedro);
                break;

            case CHASE:
                runChase();
                break;

            case BACK_OFF:
                if (drive.arrived() || stepTimer.seconds() > 1.0) {
                    if (resumeTarget != null) drive.goTo(resumeTarget);
                    step = resumeStep;
                    stepTimer.reset();
                    note("re-planned around the blockage");
                }
                break;

            case PARK:
                firing = false;
                shooter.setIntaking(false);
                shooter.setSpinning(false);
                if (!pedro) { enter(Step.DONE, "no Pedro: can't drive to park"); break; }
                if (drive.isStuck()) { handleStuck(); break; }
                if (drive.arrived()) {
                    drive.holdHere();
                    enter(Step.PARKED, "parked");
                }
                break;

            case PARKED:
            case DONE:
                firing = false;
                break;
        }
    }

    private void runShoot(boolean pedro) {
        if (pretend()) { runPretendShoot(pedro); return; }
        boolean hiveUnsafe = tracker.isTipUnsettled()
                || (tracker.hasTarget() && tracker.getTargetCell() != tracker.getUpCell());

        // Hive tipped while we're here
        if (pedro && !firing && tipMovesUs()) {
            goShoot("hive tipped: moving to the " + upCell() + " spot");
            return;
        }

        // Done: counter says empty, or the loaded sensor confirms nothing is left
        if (balls.isEmpty()) { shotDone("all balls shot"); return; }
        if (balls.confirmedEmptyWhileShooting(firing)) {
            balls.set(0);
            shotDone("loaded sensor: nothing left to shoot");
            return;
        }

        // Tags hidden (robot in the way?)
        if (tracker.hasTarget()) noTagTimer.reset();
        if (blind) {
            if (!firing) runBlindAim();          // camera LOST: don't hunt for other spots
        } else if (!firing && noTagTimer.seconds() > BLOCKED_SEC) {
            if (!pedro) { why = "can't see the hive tags, waiting"; return; }
            IfShotBlocked plan = settings.ifShotBlocked;
            if (smartMode() && plan == IfShotBlocked.BACKUP_SPOT && shotBlockedCount < 2) {
                shotBlockedCount++;
                blockedShootSpots.add(new Point(follower.pose().x(), follower.pose().y()));
                goShoot("shot blocked here: picking a different spot (" + shotBlockedCount + ")");
                return;
            }
            if (plan == IfShotBlocked.BACKUP_SPOT && !useBackupSpot) {
                useBackupSpot = true;
                goShoot("shot blocked: trying the backup spot");
                return;
            }
            if (plan == IfShotBlocked.SKIP) { shotDone("shot blocked: skipping, keeping " + balls.balls() + " balls"); return; }
            // SHOOT_ANYWAY (or backup also blocked): aim by odometry
            if (turret.getState() == Turret.State.ODOMETRY && shooter.isAtSpeed()) {
                forceFire = true;
                why = "shot blocked: aiming by odometry and firing";
            }
        }

        // Fire: start only when everything is ready, then don't pause (except unsafe hive)
        if (!firing) {
            if (readyToFire() || (forceFire && shooter.isAtSpeed())) {
                firing = true;
                balls.resetShotTimer();
                if (volleyStartBalls < 0) volleyStartBalls = balls.balls();
            }
        } else if (hiveUnsafe && !forceFire) {
            firing = false;
            why = "hive tipping: paused";
        }

        // Feeding but nothing coming out
        if (firing && balls.secSinceShot() > NO_SHOT_SEC) {
            if (jamRetries < MAX_JAM_RETRIES) {
                jamRetries++;
                enter(Step.JAM_CLEAR, "no shot detected: clearing a jam (retry " + jamRetries + " of " + MAX_JAM_RETRIES + ")");
            } else {
                balls.set(0);
                shotDone("no shots after " + MAX_JAM_RETRIES + " jam clears: assuming empty");
            }
        }
    }

    private void runIntake() {
        shooter.setIntaking(true);
        if (pretend()) { runPretendIntake(); return; }
        if (!creepDone && drive.arrived()) { creepDone = true; noGrabTimer.reset(); }
        if (balls.grabsTotal() != lastGrabs) { lastGrabs = balls.grabsTotal(); noGrabTimer.reset(); }

        // Running out of time: shoot what we have instead of waiting for a full load
        if (balls.balls() > 0) {
            Pose spot = shootSpotFor(upCell(), false, follower.pose());
            double finish = drive.estimateFromHere(spot) + SHOOT_EST_SEC
                    + drive.estimateSec(spot, parkPose()) + settings.parkMarginSec;
            if (timeLeft() < finish + 0.5) {
                shotIsFromTrip = true;
                goShoot(String.format(Locale.US, "time is short (%.1f s): shooting the %d we have", timeLeft(), balls.balls()));
                return;
            }
        }
        if (balls.isFull()) {
            markEmpty(currentFlower);   // we took a full load; assume it's spent for now
            shotIsFromTrip = true;
            goShoot("full (" + balls.balls() + "): going to shoot");
            return;
        }
        if (creepDone && noGrabTimer.seconds() > FLOWER_EMPTY_SEC) {
            // Didn't work? Try again before deciding the flower is empty.
            boolean gotNothing = balls.balls() == attemptStartBalls;
            if (gotNothing && retryIntake(currentFlower + ": grab didn't work")) return;
            if (!gotNothing && intakeTry == 0 && !balls.isFull()
                    && retryIntake(currentFlower + ": only got " + balls.balls() + ", trying for more")) return;
            markEmpty(currentFlower);
            if (balls.balls() > 0) {
                shotIsFromTrip = true;
                goShoot(currentFlower + " ran out, have " + balls.balls() + ": going to shoot");
            } else if (settings.ifFlowerEmpty == IfFlowerEmpty.SEARCH_BALLS && !pretend() && ballFinder.canSeeFloor()) {
                drive.holdHere();
                ballFinder.lookAtFloor();
                chaseTries = 0;
                enter(Step.SEARCH, currentFlower + " empty: looking for loose balls");
            } else if (settings.ifFlowerEmpty == IfFlowerEmpty.PARK) {
                goPark(currentFlower + " empty: parking (menu choice)");
            } else {
                nextTripOrPark(currentFlower + " empty");
            }
        }
    }

    /** PRETEND shooting: the moment the robot is at the spot and stopped, every ball is fired. */
    private void runPretendShoot(boolean pedro) {
        if (pedro && tipMovesUs()) {
            goShoot("hive tipped: moving to the " + upCell() + " spot");
            return;
        }
        if (!readyToFire()) { why = "PRETEND: settling at the shooting spot"; return; }
        int n = balls.balls();
        while (!balls.isEmpty()) balls.pretendShot();
        volleys++;
        String tip = "";
        int tipAfter = settings.pretendTip.afterVolley;
        boolean tipNow;
        if (tipAfter < 0) {                       // REALISTIC: count pollen in the up cell
            pollenInUpCell += n;
            tipNow = pollenInUpCell >= pollenToTip;
        } else {
            tipNow = !pretendTipped && tipAfter > 0 && volleys >= tipAfter;
        }
        if (tipNow) {
            pretendTipped = true;
            tippedOnce = true;
            sinceTipTimer.reset();
            Cell now = upCell() == Cell.FAR ? Cell.AUDIENCE : Cell.FAR;
            tracker.forceUpCell(now);
            tip = String.format(Locale.US, ". PRETEND: %d pollen in the cell TIPPED the hive (+20), %s cell is up now",
                    pollenInUpCell, now);
            pollenInUpCell = 0;
            pollenToTip = PRETEND_NEXT_TIP_POLLEN;
        } else if (tipAfter < 0) {
            tip = String.format(Locale.US, " (%d/%d pollen to tip)", pollenInUpCell, pollenToTip);
        }
        shotDone("PRETEND fired " + n + " (volley " + volleys + ")" + tip);
    }

    /** PRETEND intake: the moment the robot reaches the flower it takes what the flower has. */
    private void runPretendIntake() {
        if (!drive.arrived()) { why = "creeping into " + currentFlower; return; }
        int left = pretendFlowerBalls.containsKey(currentFlower)
                ? pretendFlowerBalls.get(currentFlower) : PRETEND_BALLS_PER_FLOWER;
        int took = 0;
        while (left > 0 && !balls.isFull()) { balls.pretendGrab(); left--; took++; }
        pretendFlowerBalls.put(currentFlower, left);
        if (took == 0 && retryIntake("PRETEND: " + currentFlower + " grab didn't work")) return;
        if (left == 0) markEmpty(currentFlower);
        if (balls.balls() > 0) {
            shotIsFromTrip = true;
            goShoot("PRETEND grabbed " + took + " from " + currentFlower + ", have " + balls.balls());
        } else {
            markEmpty(currentFlower);
            if (settings.ifFlowerEmpty == IfFlowerEmpty.PARK) goPark(currentFlower + " is EMPTY: parking");
            else nextTripOrPark(currentFlower + " is EMPTY");
        }
    }

    /** Stand still and look at the floor for a ball. */
    private void runSearch(boolean pedro) {
        if (!pedro) { enter(Step.DONE, "no Pedro"); return; }
        Pose ball = ballFinder.update(follower.pose(), turret.getAngleDeg());
        if (ball != null) {
            chaseTarget = ball;
            chaseStartBalls = balls.balls();
            shooter.setIntaking(true);
            drive.goTo(intakePoseFor(ball), INTAKE_POWER * 1.5);
            enter(Step.CHASE, String.format(Locale.US, "saw a ball at (%.0f, %.0f): chasing it", ball.x(), ball.y()));
        } else if (stepTimer.seconds() > SEARCH_LOOK_SEC) {
            ballFinder.lookAtHive();
            nextTripOrPark("no loose balls seen");
        }
    }

    /** Drive at the ball with the intake on, updating the target as the camera sees it better. */
    private void runChase() {
        shooter.setIntaking(true);
        Pose ball = ballFinder.update(follower.pose(), turret.getAngleDeg());
        if (ball != null && chaseTarget != null && ball.distance(chaseTarget) > 4) {
            chaseTarget = ball;
            drive.goTo(intakePoseFor(ball), INTAKE_POWER * 1.5);
        }
        if (drive.isStuck()) { handleStuck(); return; }
        boolean grabbed = balls.balls() > chaseStartBalls;
        if (grabbed && !balls.isFull()) {
            // got one: look for another while there's time
            chaseStartBalls = balls.balls();
            chaseTries = 0;
            drive.holdHere();
            enter(Step.SEARCH, "grabbed a loose ball (" + balls.balls() + "), looking for more");
        } else if (balls.isFull() || (drive.arrived() && stepTimer.seconds() > 0.5) || stepTimer.seconds() > CHASE_MAX_SEC) {
            if (balls.balls() > 0) { shotIsFromTrip = true; goShoot("done chasing, have " + balls.balls()); }
            else if (chaseTries < MAX_CHASE_RETRIES) {
                chaseTries++;
                drive.holdHere();
                ballFinder.lookAtFloor();
                enter(Step.SEARCH, "missed the ball: re-detecting and trying again (retry "
                        + chaseTries + " of " + MAX_CHASE_RETRIES + ")");
            }
            else { ballFinder.lookAtHive(); nextTripOrPark("missed the loose ball " + (chaseTries + 1) + " times"); }
        }
    }

    /** Where the robot center should be so the intake front lands on the ball. */
    private Pose intakePoseFor(Pose ball) {
        Pose here = follower.pose();
        double dir = Math.atan2(ball.y() - here.y(), ball.x() - here.x());
        double back = FieldMap.INTAKE_FRONT_FROM_CENTER_IN - 1;
        return new Pose(ball.x() - back * Math.cos(dir), ball.y() - back * Math.sin(dir), dir);
    }

    /**
     * Grab failed: if there are retries left AND time for a retry plus the rest of the trip and
     * parking, back out and go again. Returns false if it's time to give up on this flower.
     */
    private boolean retryIntake(String reason) {
        if (follower == null || intakeTry >= MAX_INTAKE_RETRIES) return false;
        Pose spot = shootSpotFor(upCell(), false, follower.pose());
        Pose back = backOutPose(currentFlower);
        double need = drive.estimateFromHere(back) + drive.estimateSec(back, map.flower(currentFlower)) + INTAKE_EST_SEC
                + drive.estimateSec(map.flower(currentFlower), spot) + SHOOT_EST_SEC
                + drive.estimateSec(spot, parkPose()) + settings.parkMarginSec;
        if (timeLeft() < need) {
            note(reason + ": no time for a retry");
            return false;
        }
        intakeTry++;
        drive.goTo(back, INTAKE_POWER * 1.5);
        enter(Step.RETRY_INTAKE, reason + ". RETRY " + intakeTry + " of " + MAX_INTAKE_RETRIES
                + ": backing out to realign");
        return true;
    }

    /** RETRY_BACK_IN straight back out of the flower. Garden: back to the sweep start, sweep again. */
    private Pose backOutPose(Flower f) {
        if (f == Flower.GARDEN) {
            Pose st = map.flowerApproach(f);
            return new Pose(st.x() - RETRY_BACK_IN * Math.cos(st.heading()),
                    st.y() - RETRY_BACK_IN * Math.sin(st.heading()), st.heading());
        }
        Pose p = map.flower(f);
        return new Pose(p.x() - RETRY_BACK_IN * Math.cos(p.heading()), p.y() - RETRY_BACK_IN * Math.sin(p.heading()), p.heading());
    }

    /** Retry k (1-based): the flower spot shifted / angled by RETRY_PATTERN[k-1]. */
    private Pose retryPose(Flower f, int k) {
        Pose p = map.flower(f);
        double[] r = RETRY_PATTERN[Math.min(k, RETRY_PATTERN.length) - 1];
        double h = p.heading();
        double side = r[0], reach = r[2];
        return new Pose(p.x() + reach * Math.cos(h) - side * Math.sin(h),
                p.y() + reach * Math.sin(h) + side * Math.cos(h), h + Math.toRadians(r[1]));
    }

    // ================= CAMERA LOST / POSITION FIX =================

    /** Watch the camera: no pictures for CAMERA_DEAD_SEC (or unplugged) = blind. */
    private void updateBlind() {
        boolean dead = !tracker.isConnected() || frameTimer.seconds() > CAMERA_DEAD_SEC;
        if (dead && !blind) {
            blind = true;
            aimBlindAt(upCell());
            note("CAMERA LOST: shooting from known spots, aiming by odometry at the " + upCell() + " cell");
        } else if (!dead && blind) {
            blind = false;
            blindHolding = false;
            turret.setTrackingEnabled(true);
            if (blindForcedTip) { tracker.forceUpCell(null); blindForcedTip = false; }  // camera decides again
            note("camera back: normal aiming");
        }
    }

    /** Point the turret's odometry aiming at a cell (instead of the middle of the hive). */
    private void aimBlindAt(Cell cell) {
        double[] c = map.cellPosition(cell);
        turret.setHiveFieldPosition(c[0], c[1]);
    }

    /**
     * Blind shot: the robot is at a known spot, so aim from odometry alone.
     *   With the turret encoder: the turret aims at the up cell's field position.
     *   Without it: the turret can't be trusted to move, so it stays still and the ROBOT turns.
     */
    private void runBlindAim() {
        boolean aimed;
        if (turret.hasEncoder()) {
            turret.setTrackingEnabled(true);
            aimed = turret.getState() == Turret.State.ODOMETRY && Math.abs(turret.getErrorDeg()) < BLIND_AIM_TOL_DEG;
            why = "CAMERA LOST: turret aiming by odometry at the " + upCell() + " cell";
        } else {
            turret.setTrackingEnabled(false);
            Pose p = follower.pose();
            double[] c = map.cellPosition(upCell());
            double want = Math.atan2(c[1] - p.y(), c[0] - p.x()) - Math.toRadians(turret.getAngleDeg());
            if (!blindHolding) { follower.hold(new Pose(p.x(), p.y(), want)); blindHolding = true; }
            double err = Math.toDegrees(Math.atan2(Math.sin(want - p.heading()), Math.cos(want - p.heading())));
            aimed = Math.abs(err) < BLIND_AIM_TOL_DEG && Math.abs(follower.velocity().omega) < 0.15;
            why = "CAMERA LOST, no turret encoder: turning the robot to face the " + upCell() + " cell";
        }
        if (aimed && shooter.isAtSpeed() && !forceFire) {
            forceFire = true;
            note("CAMERA LOST: aimed by odometry, firing");
        }
    }

    /** Runs right before every drive: use a waiting AprilTag position fix (never mid-shot). */
    private void applyTagFix() {
        if (follower == null || tagFix == null) return;
        Pose fixed = tagFix.takeFix(follower.pose());
        if (fixed == null) return;
        follower.setPose(fixed);
        note(String.format(Locale.US, "AprilTag fix: odometry was %.1f in off, corrected", tagFix.lastFixIn()));
    }

    // ================= DECISIONS =================

    private void shotDone(String reason) {
        if (homeSpot == null && follower != null) homeSpot = follower.pose();   // where the preloads were shot
        boolean wasBlind = blind;
        if (volleyStartBalls >= 0) {
            pollenSinceTip += Math.max(0, volleyStartBalls - balls.balls());
            volleyStartBalls = -1;
        }
        if (wasBlind && !pretend() && pollenSinceTip >= POLLEN_TO_TIP) {
            // Can't see the hive: 8 in the up cell tips it, so GUESS the other cell is up now.
            Cell now = upCell() == Cell.FAR ? Cell.AUDIENCE : Cell.FAR;
            tracker.forceUpCell(now);
            blindForcedTip = true;
            lastUpCell = now;
            pollenSinceTip = 0;
            tippedOnce = true;
            sinceTipTimer.reset();
            aimBlindAt(now);
            reason += String.format(Locale.US, ". CAMERA LOST: %d+ pollen shot in, GUESSING it tipped -> %s cell up",
                    POLLEN_TO_TIP, now);
        }
        firing = false;
        forceFire = false;
        blindHolding = false;
        jamRetries = 0;
        shotBlockedCount = 0;
        useBackupSpot = false;
        if (shotIsFromTrip) tripsDone++;
        shotIsFromTrip = false;
        if (follower == null) { enter(Step.DONE, reason + ". No Pedro: done"); return; }
        nextTripOrPark(reason);
    }

    /** Pick the fastest flower if there's a trip left AND time for it; otherwise park. */
    private void nextTripOrPark(String reason) {
        if (tripsDone >= settings.trips.count) { goPark(reason + ". All " + tripsDone + " trips done"); return; }
        Flower f = bestFlower();
        if (f == null) { goPark(reason + ". No usable flowers right now"); return; }

        Pose spot = shootSpotFor(upCell(), false, follower.pose());
        double need = tripCost(f) + SHOOT_EST_SEC + drive.estimateSec(spot, parkPose()) + settings.parkMarginSec;
        if (timeLeft() < need) {
            goPark(String.format(Locale.US, "%s. Trip to %s needs %.1f s, only %.1f s left",
                    reason, f, need, timeLeft()));
            return;
        }
        currentFlower = f;
        creepDone = false;
        intakeTry = 0;
        lastGrabs = balls.grabsTotal();
        replanTimer.reset();
        drive.goTo(map.flowerApproach(f), settings.speed.maxPower, true);   // roll through, no stop
        enter(Step.DRIVE_TO_FLOWER, String.format(Locale.US, "%s. Trip %d: %s%s (%.1f s needed, %.1f s left)",
                reason, tripsDone + 1, f,
                f == Flower.GARDEN && settings.gardenFirst && tripsDone == 0 ? " (garden first)" : " is fastest",
                need, timeLeft()));
    }

    /** Seconds: here -> flower -> grab -> the shooting spot for the cell that's up RIGHT NOW. */
    private double tripCost(Flower f) {
        return drive.estimateFromHere(map.flowerApproach(f)) + INTAKE_EST_SEC
                + drive.estimateSec(map.flower(f), shootSpotFor(upCell(), false, map.flower(f)));
    }

    /** Garden first (if chosen) on trip 1, otherwise the fastest usable pickup spot. */
    private Flower bestFlower() {
        double now = matchClock == null ? 0 : matchClock.seconds();
        if (settings.gardenFirst && tripsDone == 0 && usable(Flower.GARDEN, now)) return Flower.GARDEN;
        Flower best = null;
        double bestCost = Double.MAX_VALUE;
        for (Flower f : settings.flowers) {
            if (!usable(f, now)) continue;
            double c = tripCost(f);
            if (c < bestCost) { bestCost = c; best = f; }
        }
        return best;
    }

    /** Allowed in the menu, not the partner's, and not found empty. */
    private boolean usable(Flower f, double now) {
        if (!settings.flowers.contains(f)) return false;
        Double empty = emptyAt.get(f);
        if (empty != null && now - empty < FLOWER_RETRY_SEC) return false;
        Pose p = map.flower(f);
        return partnerZone == null || !partnerZone.contains(new Point(p.x(), p.y()));
    }

    private void markEmpty(Flower f) {
        if (f != null) emptyAt.put(f, matchClock == null ? 0 : matchClock.seconds());
    }

    private void goShoot(String reason) {
        ballFinder.lookAtHive();        // shooting needs a fresh look at the hive
        shootCell = upCell();
        if (follower == null) { enter(Step.SHOOT, reason); return; }
        Pose here = follower.pose();
        shootTarget = smartMode() && !useBackupSpot && !blind   // blind: the known, planned spot
                ? smartSpot(shootCell, here, nextAfterShot())
                : shootSpotFor(shootCell, useBackupSpot, here);
        if (shootTarget.distance(here) < 1) {
            enter(Step.SHOOT, reason + " (" + shootCell + " up): shooting right here");
            return;
        }
        drive.goTo(shootTarget);
        double[] c = map.cellPosition(shootCell);
        enter(Step.DRIVE_TO_SHOOT, String.format(Locale.US, "%s (%s up) -> shooting spot (%.0f, %.0f), %.0f in from the cell",
                reason, shootCell, shootTarget.x(), shootTarget.y(),
                Math.hypot(c[0] - shootTarget.x(), c[1] - shootTarget.y())));
    }

    private void goPark(String reason) {
        ballFinder.lookAtHive();
        lockedPark = parkPose();     // decide once, then commit (no flip-flopping)
        drive.goTo(lockedPark);
        enter(Step.PARK, reason + String.format(Locale.US, " -> park at (%.0f, %.0f)", lockedPark.x(), lockedPark.y()));
    }

    private boolean mustParkNow() {
        if (step == Step.PARK || step == Step.PARKED || step == Step.DONE || step == Step.BACK_OFF) return false;
        boolean due = timeLeft() <= parkCost();
        if (due) { lockedPark = parkPose(); drive.goTo(lockedPark); }
        return due;
    }

    private double parkCost() { return drive.estimateFromHere(parkPose()) + settings.parkMarginSec; }

    /** NEAREST = whichever park spot is closer from where the robot is right now. */
    private Pose parkPose() {
        if (lockedPark != null) return lockedPark;
        if (settings.park != AutoSettings.ParkSpot.NEAREST || follower == null) return map.park(settings.park);
        Pose a = map.park(AutoSettings.ParkSpot.A), b = map.park(AutoSettings.ParkSpot.B);
        Pose here = follower.pose();
        return here.distance(a) <= here.distance(b) ? a : b;
    }

    private double timeLeft() {
        return matchClock == null ? AUTO_LENGTH_SEC : Math.max(0, AUTO_LENGTH_SEC - matchClock.seconds());
    }

    private void handleStuck() {
        if (drive.underHive() && !shortcutBanned) {
            shortcutBanned = true;   // robots park/wait under there: don't risk it again
            note("blocked UNDER THE HIVE: going around it for the rest of auto");
        }
        drive.markBlockedAhead();
        Pose goingTo = currentTarget();
        if (stuckTarget != null && goingTo != null && stuckTarget.distance(goingTo) < 1) stuckOnTarget++;
        else { stuckTarget = goingTo; stuckOnTarget = 1; }

        if (stuckOnTarget > MAX_STUCK_PER_TARGET && step != Step.PARK) {
            // Give up on this target
            if (step == Step.DRIVE_TO_FLOWER && currentFlower != null) {
                markEmpty(currentFlower);
                nextTripOrPark("blocked from " + currentFlower + " twice");
            } else if (step == Step.DRIVE_TO_SHOOT) {
                enter(Step.SHOOT, "blocked from the shooting spot twice: shooting from here");
            }
            return;
        }
        resumeStep = step;
        resumeTarget = goingTo;
        drive.backOff(BACK_OFF_IN);
        enter(Step.BACK_OFF, "STUCK (robot in the way?): backing off and re-planning");
    }

    private Pose currentTarget() {
        switch (step) {
            case DRIVE_TO_SHOOT: return shootTarget;
            case DRIVE_TO_FLOWER: return currentFlower == null ? null : map.flowerApproach(currentFlower);
            case PARK: return parkPose();
            default: return null;
        }
    }

    /**
     * Where to shoot from, per the menu's SHOOTING SPOT choice. The turret aims at whichever
     * cell is up, so one spot can work for both cells.
     *   SAME_SPOT   the spot the preloads were shot from, every time
     *   NEAREST     whichever shooting spot is closest to 'from'
     *   UP_CELL     the spot in front of the up cell
     * backup = the backup spot when the shot is blocked.
     */
    private Pose shootSpotFor(Cell cell, boolean backup, Pose from) {
        if (backup) return map.shootSpot(cell, true);
        switch (settings.shootSpot) {
            case SMART:
            case SMART_MOVING:
                return smartSpot(cell, from, null);
            case SAME_SPOT:
                return homeSpot != null ? homeSpot : map.shootSpot(cell, false);
            case NEAREST: {
                Pose a = map.shootSpot(Cell.AUDIENCE, false), f = map.shootSpot(Cell.FAR, false);
                return from.distance(a) <= from.distance(f) ? a : f;
            }
            default:
                return map.shootSpot(cell, false);
        }
    }

    /**
     * Pick a shooting spot ANYWHERE on our side (the turret aims and the launcher speed follows
     * the distance, so no fixed spot is needed). Every candidate on a grid is checked:
     *   - on our half, away from walls, not touching the hive / partner zone / places we got stuck
     *   - not near a spot where a robot blocked our shot
     *   - distance to the up cell within the shot table's range
     *   - in front of the tag face (camera can read the tags)
     * and scored: time to get there + time from there to where we go NEXT
     *             + a small penalty for being far from the ideal shooting distance.
     * "Right where we are" is a candidate too, so if the robot is already in a good spot it
     * shoots without moving.
     */
    private Pose smartSpot(Cell cell, Pose from, Pose next) {
        double[] c = map.cellPosition(cell);
        Pose best = null;
        double bestCost = Double.MAX_VALUE;
        if (goodShotFrom(from.x(), from.y(), cell)) {
            best = from;
            bestCost = next == null ? 0 : drive.estimateSec(from, next) - AutoDrive.SETTLE_SEC;
            bestCost += shotPenalty(from.x(), from.y(), c);
        }
        for (double x = FieldMap.WALL_MARGIN_IN; x <= 144 - FieldMap.WALL_MARGIN_IN; x += SPOT_GRID_IN) {
            for (double y = FieldMap.WALL_MARGIN_IN; y <= 144 - FieldMap.WALL_MARGIN_IN; y += SPOT_GRID_IN) {
                if (!goodShotFrom(x, y, cell)) continue;
                double h = next != null ? Math.atan2(next.y() - y, next.x() - x) : Math.atan2(c[1] - y, c[0] - x);
                Pose p = new Pose(x, y, h);
                double cost = drive.estimateSec(from, p) + (next == null ? 0 : drive.estimateSec(p, next))
                        + shotPenalty(x, y, c);
                if (cost < bestCost) { bestCost = cost; best = p; }
            }
        }
        return best != null ? best : map.shootSpot(cell, false);
    }

    /** Worse shots cost "pretend seconds": far from the ideal distance, or from the side of the hive. */
    private double shotPenalty(double x, double y, double[] cell) {
        double r = Math.hypot(cell[0] - x, cell[1] - y);
        double[] n = map.faceNormal();
        double cos = ((x - cell[0]) * n[0] + (y - cell[1]) * n[1]) / Math.max(1e-6, r);
        double angleDeg = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, cos))));
        return Math.abs(r - FieldMap.SHOT_IDEAL_RANGE_IN) * RANGE_PENALTY_SEC_PER_IN
                + angleDeg * ANGLE_PENALTY_SEC_PER_DEG;
    }

    /** Can the robot shoot at this cell from (x, y)? */
    private boolean goodShotFrom(double x, double y, Cell cell) {
        if (!map.onOurSide(x, y)) return false;
        double[] c = map.cellPosition(cell);
        double dx = x - c[0], dy = y - c[1];
        double r = Math.hypot(dx, dy);
        if (r < FieldMap.SHOT_MIN_RANGE_IN || r > FieldMap.SHOT_MAX_RANGE_IN) return false;
        double[] n = map.faceNormal();
        if ((dx * n[0] + dy * n[1]) / r < Math.cos(Math.toRadians(FieldMap.MAX_TAG_ANGLE_DEG))) return false;
        Point pt = new Point(x, y);
        // Never stop under the hive (robots, falling pollen; G409 says don't wait there).
        if (drive != null && drive.shortcutZone() != null
                && new CircleZone(pt, FieldMap.ROBOT_WIDTH_IN / 2).isInside(drive.shortcutZone())) return false;
        // Never shoot while sitting at a pickup spot (against the wall, turret aiming backwards).
        for (Flower f : Flower.values()) {
            Pose fp = map.flower(f);
            if (Math.hypot(fp.x() - x, fp.y() - y) < NO_SHOOT_NEAR_PICKUP_IN) return false;
        }
        for (Point b : blockedShootSpots) if (b.distanceTo(pt) < BLOCKED_SPOT_RADIUS_IN) return false;
        if (drive != null) {
            Zone footprint = new CircleZone(pt, FieldMap.ROBOT_WIDTH_IN / 2);
            for (Zone z : drive.obstacles()) if (footprint.isInside(z)) return false;
        }
        return true;
    }

    /** Where we go right after this shot: the next pickup, or park. */
    private Pose nextAfterShot() {
        int afterThis = tripsDone + (shotIsFromTrip ? 1 : 0);
        if (afterThis >= settings.trips.count) return parkPose();
        double now = matchClock == null ? 0 : matchClock.seconds();
        Pose here = follower.pose(), best = null;
        for (Flower f : settings.flowers) {
            if (!usable(f, now) || f == currentFlower) continue;
            Pose a = map.flowerApproach(f);
            if (best == null || here.distance(a) < here.distance(best)) best = a;
        }
        return best != null ? best : parkPose();
    }

    /** May the next drive go under the hive? Menu says yes, not blocked there before, not tipping. */
    private boolean shortcutOk() {
        if (!settings.underHive || shortcutBanned) return false;
        if (tracker.isTipUnsettled()) return false;                              // tipping right now
        if (tippedOnce && sinceTipTimer.seconds() < UNDER_HIVE_AFTER_TIP_SEC) return false;
        return true;
    }

    private boolean smartMode() {
        return settings.shootSpot == AutoSettings.ShootSpot.SMART || settings.shootSpot == AutoSettings.ShootSpot.SMART_MOVING;
    }

    /**
     * The hive tipped: does that mean DRIVING somewhere? Only if the menu says follow the up cell
     * AND the new cell's shooting spot is a different place. Otherwise the turret just aims at
     * the new up cell from where we are.
     */
    private boolean tipMovesUs() {
        Cell u = upCell();
        if (u == shootCell || !tracker.isTipConfirmed() || settings.ifHiveTips != IfHiveTips.GO_TO_UP_SIDE) return false;
        Pose here = follower.pose();
        boolean moves = shootSpotFor(u, useBackupSpot, here).distance(shootSpotFor(shootCell, useBackupSpot, here)) > 2;
        if (!moves) { shootCell = u; note("hive tipped: " + u + " is up, aiming at it from the same spot"); }
        return moves;
    }

    private boolean readyToFire() {
        if (pretend()) {
            if (follower == null) return true;
            if (settings.shootSpot == AutoSettings.ShootSpot.SMART_MOVING)
                return goodShotFrom(follower.pose().x(), follower.pose().y(), upCell());
            return drive.arrived() && follower.velocity().linSpeed() < PRETEND_SETTLED_SPEED;
        }
        return tracker.isShotAllowed() && turret.isSteadyOnTarget() && shooter.isAtSpeed();
    }

    private Cell upCell() {
        Cell c = tracker.getUpCell();
        return c == null ? Cell.AUDIENCE : c;
    }

    private void enter(Step s, String reason) {
        if (s != Step.SHOOT && s != Step.JAM_CLEAR) firing = false;
        if (s == Step.SHOOT) noTagTimer.reset();
        step = s;
        stepTimer.reset();
        note(reason);
    }

    private void note(String reason) {
        why = reason;
        double t = matchClock == null ? 0 : matchClock.seconds();
        log.add(String.format(Locale.US, "%5.1fs %-15s %s", t, step, reason));
    }

    // ================= SCREEN / LOG =================

    private void showTelemetry(boolean pedro) {
        if (pretend()) telemetry.addLine("PRETEND MODE: mechanisms off");
        telemetry.addData("STEP", "%s  (%.1f s)", step, stepTimer.seconds());
        telemetry.addData("WHY", why);
        telemetry.addData("TIME LEFT", pedro
                ? String.format(Locale.US, "%.1f s   (park needs %.1f s)", timeLeft(), parkCost())
                : String.format(Locale.US, "%.1f s", timeLeft()));
        telemetry.addData("BALLS", balls.describe() + (pretend() ? "  (pretend)" : "  via " + balls.grabMethod()));
        if (balls.hasLoadedSensor()) telemetry.addData("LOADED", balls.isLoaded() ? "ball waiting at the launcher" : "empty");
        if (intakeTry > 0 || chaseTries > 0 || jamRetries > 0) {
            telemetry.addData("RETRIES", "grab %d/%d  chase %d/%d  jam %d/%d", intakeTry, MAX_INTAKE_RETRIES,
                    chaseTries, MAX_CHASE_RETRIES, jamRetries, MAX_JAM_RETRIES);
        }
        telemetry.addData("TRIPS", "%d / %s   flower %s   empty %s", tripsDone,
                settings.trips.count == 99 ? "max" : String.valueOf(settings.trips.count),
                currentFlower == null ? "-" : currentFlower, emptyAt.keySet());
        telemetry.addData("SHOT", (readyToFire() ? "READY  " : "not ready  ") + solver.describe()
                + (firing ? "  FIRING" : ""));
        telemetry.addData("HIVE", "%s up%s, aiming at %s", upCell(), tracker.isTipUnsettled() ? " (TIPPING)" : "",
                tracker.hasTarget() ? tracker.getTargetCell() : "nothing");
        if (pedro) {
            Pose p = follower.pose();
            telemetry.addData("POSE", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("DRIVE", "%s, planned in %.0f ms, learned speed %.0f in/s",
                    drive.note(), drive.lastPlanMs(), drive.learnedAvgSpeed());
            telemetry.addData("UNDER HIVE", "%s%s", shortcutOk() ? "allowed if faster" : "not now",
                    drive.underHive() ? "  (UNDER IT NOW)" : "");
            tagFix.addTelemetry(telemetry);
            if (blind) telemetry.addLine("!! CAMERA LOST: shooting from known spots, aiming by odometry !!");
            if (partnerZone != null && drive.robotZone().isInside(partnerZone)) {
                telemetry.addLine("!! INSIDE THE PARTNER'S ZONE !!");
            }
        }
        telemetry.addData("CAMERA", ballFinder.describe());
        shooter.addTelemetry(telemetry);
        telemetry.update();
    }

    private void saveLog() {
        try {
            StringBuilder sb = new StringBuilder("PLAN: " + settings.plan() + "\n");
            for (String line : log) sb.append(line).append('\n');
            File f = new File(AppUtil.ROBOT_DATA_DIR, "auto_log.txt");
            //noinspection ResultOfMethodCallIgnored
            f.getParentFile().mkdirs();
            ReadWriteFile.writeFile(f, sb.toString());
        } catch (Exception ignored) {
        }
    }
}
