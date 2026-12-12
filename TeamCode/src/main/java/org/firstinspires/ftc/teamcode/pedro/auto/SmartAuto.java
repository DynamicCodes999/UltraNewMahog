package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.RobotSettings;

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
 * The one auto for every match. Set it up in INIT with the menu after talking to your partner.
 *
 * Instead of playing back a fixed list of moves, it checks the robot and the field every loop
 * (position, time left, balls, hive tags, which cell is up, whether it's stuck) and picks what to
 * do next. The usual order is:
 *
 *   delay, shoot preloads, then per trip: drive to a flower, intake, drive to shoot, shoot. Then park.
 *
 * From any step:
 *   - If the time left is about what it takes to drive to park, it parks.
 *   - Before each trip it checks there's time for the flower, the shot and parking. If not, it parks.
 *   - If it's pushing but not moving, it backs off, marks that spot blocked and plans around it.
 *   - It never shoots at a down cell or a hive that's tipping.
 *
 * Without Pedro (Constants.create() returns null) it only shoots the preloads from the start spot.
 */
@Autonomous(name = "SmartAuto", group = "auto", preselectTeleOp = "drive")
public class SmartAuto extends LinearOpMode {

    public static double AUTO_LENGTH_SEC = 30;

    /**
     * Pretend mode (off: SmartAuto runs the real launcher, feeder, intake, gate and turret; the
     * ScrimmageAuto OpMode is always pretend). In pretend mode the intake, feeder and launcher stay
     * off, the robot drives the real paths, the turret tracks for real, and it pretends the rest:
     *   shot: once it's stopped at the shooting spot, every ball counts as fired
     *   grab: once it reaches a flower, it takes what the flower has (each starts with
     *         PRETEND_BALLS_PER_FLOWER, so a second visit finds it empty)
     *   tip:  after the volley picked in the menu, or a real tip the camera sees
     */
    public static boolean PRETEND_MECHANISMS = false;
    public static int PRETEND_BALLS_PER_FLOWER = 4;   // flowers AND the garden start with 4 (manual 10.3.1)
    /**
     * Pollen it takes to tip the hive. The up cell starts the match with 3 nectar in it (field
     * setup guide), so the first tip takes only 3 pollen: our 4 preloads tip it with one to spare.
     * The new up cell starts empty, so every tip after that takes 8. Balls past a tip land in the
     * new up cell and count toward the next one.
     */
    public static int FIRST_TIP_POLLEN = 3, NEXT_TIP_POLLEN = 8;
    /** Counts as stopped below this speed (in/s). */
    public static double PRETEND_SETTLED_SPEED = 2;

    // ---- Retries ----
    /** After a failed grab at a flower, back out and try again this many times. */
    public static int MAX_INTAKE_RETRIES = 2;
    /** Back out this far before re-trying a grab. */
    public static double RETRY_BACK_IN = 4;
    /**
     * How each retry comes back in: {sideways in (+ = left), turn deg (+ = left), extra reach in}.
     * All zeros means it backs up RETRY_BACK_IN and drives into the same spot again. If balls get
     * missed off to one side, try {2, 10, 0} and {-2, -10, 0}.
     */
    public static double[][] RETRY_PATTERN = {
            {0, 0, 0},
            {0, 0, 0},
    };
    /** Retries creep in slower than the first try (fraction of INTAKE_POWER). */
    public static double RETRY_CREEP_SCALE = 0.8;
    /** After missing a loose ball, look again and chase this many more times. */
    public static int MAX_CHASE_RETRIES = 2;
    /** On a jam while shooting, eject and feed again this many times. */
    public static int MAX_JAM_RETRIES = 2;

    /** How long to look at the floor for loose balls before giving up. */
    public static double SEARCH_LOOK_SEC = 1.0;
    /** Give up on a loose ball after chasing it this long. */
    public static double CHASE_MAX_SEC = 2.5;

    /** Subclasses (ScrimmageAuto) override these. */
    protected boolean pretend() { return PRETEND_MECHANISMS; }
    protected boolean shortMenu() { return false; }
    protected String title() { return "SMART AUTO"; }
    /** Time estimates, only used to check whether there's time for something. */
    public static double INTAKE_EST_SEC = 1.5;
    public static double SHOOT_EST_SEC = 1.5;
    /** Creep speed into the flower. */
    public static double INTAKE_POWER = 0.35;
    /**
     * The flower spot is a little past the tip, so the bumper often stops against the flower before
     * Pedro gets there. Stopped (under CREEP_STOPPED_SPEED in/s for CREEP_STOPPED_SEC) or creeping
     * longer than CREEP_MAX_SEC counts as in the flower, and then it holds still instead of pushing.
     */
    public static double CREEP_STOPPED_SPEED = 1.5;
    public static double CREEP_STOPPED_SEC = 0.3;
    public static double CREEP_MAX_SEC = 2.0;
    /** Turn the intake on this far before reaching the flower. */
    public static double INTAKE_EARLY_IN = 14;
    /**
     * Whether to believe the intake-motor grab count. Off until AutoTest 6 shows it counts every
     * ball: with it off, every pickup is followed by a shot, even if it counted nothing.
     */
    public static boolean TRUST_GRAB_COUNT = false;
    /** With TRUST_GRAB_COUNT off and a count of 0, assume this many came in. */
    public static int ASSUMED_BALLS_PER_PICKUP = 2;
    /** At a flower, no new ball for this long means it's empty. */
    public static double FLOWER_EMPTY_SEC = 0.6;
    /**
     * With TRUST_GRAB_COUNT off it can't tell when balls come in, so it sits in the flower with the
     * intake on this long (after it's all the way in) before going to shoot.
     */
    public static double PICKUP_DWELL_SEC = 1.5;
    /**
     * With TRUST_GRAB_COUNT off, each flower is visited up to this many times (each holds 4 and one
     * visit usually gets 1 or 2) before it counts as empty.
     */
    public static int VISITS_PER_FLOWER = 2;
    /** Try an empty flower again after this long (nothing refills during auto). */
    public static double FLOWER_RETRY_SEC = 999;
    /** While driving to a flower, switch if another one is now this many seconds faster. */
    public static double SWITCH_GAIN_SEC = 1.0;
    /** No driving under the hive for this long after it tips (pollen raining down, G409). */
    public static double UNDER_HIVE_AFTER_TIP_SEC = 2.0;
    /** How often it re-checks its choices while driving, s. */
    public static double REPLAN_EVERY_SEC = 0.2;
    /**
     * A volley ends once no ball has gone out for this long (each ball makes the launcher dip),
     * like drivetest. The ball count is only a guess, so this decides, not the count.
     */
    public static double VOLLEY_DONE_SEC = 1.0;
    /** Gate open with no ball out at all for this long: the robot is empty (or jammed). */
    public static double NO_SHOT_SEC = 1.5;
    /**
     * On no shot at all, spit out and try again (JAM_CLEAR). Off: counting shots from launcher dips
     * isn't tested yet, and a missed count would make it spit good balls out.
     */
    public static boolean JAM_CLEAR = false;
    public static double JAM_EJECT_SEC = 0.3;
    /** Tags hidden this long at the shooting spot means the shot is blocked (the turret needs a moment to find them). */
    public static double BLOCKED_SEC = 1.0;
    /** At a shooting spot the robot faces the hive, so it's well inside the turret's small range. */
    public static double TURRET_REACH_MARGIN_DEG = 10;
    /** No new camera frame for this long (or unplugged) means the camera is lost. */
    public static double CAMERA_DEAD_SEC = 1.0;
    /** With the camera lost, fire once the turret (or robot) points within this of the cell. */
    public static double BLIND_AIM_TOL_DEG = 2.0;
    /** Start shooting this close to the spot if aimed and at speed. */
    public static double SHOOT_ON_ARRIVAL_IN = 6;
    public static double BACK_OFF_IN = 5;
    public static int MAX_STUCK_PER_TARGET = 2;

    enum Step { DELAY, DRIVE_TO_SHOOT, SHOOT, JAM_CLEAR, DRIVE_TO_FLOWER, PLOW_DOWN, INTAKE, RETRY_INTAKE, PLOW_OUT, SEARCH, CHASE, BACK_OFF, PARK, PARKED, DONE }

    // hardware / subsystems
    private Follower follower;
    private AutoDrive drive;
    private RobotMotion motion;
    private HiveTracker tracker;
    private Turret turret;
    private Shooter shooter;
    private Plow plow;
    // Plow: where to creep once it's down, and where the auto was headed when it left the flower.
    private Pose creepTarget;
    private double creepPower;
    private String creepWhy = "";
    private Flower plowFlower;
    private Pose plowDeep = null;          // deepest point in the flower, where backing out starts
    private double plowHeading = 0;
    private boolean plowPushing = false;
    private Step afterPlowStep;
    private Pose afterPlowTarget;
    private double afterPlowPower;
    private boolean afterPlowPass, plowRaising = false;
    private ShotSolver solver;
    private BallCounter balls = new BallCounter();
    private BallFinder ballFinder;
    private final Map<Flower, Integer> pretendFlowerBalls = new EnumMap<>(Flower.class);
    private boolean pretendTipped = false;
    private int intakeTry = 0;          // 0 is the first try at this flower
    private int attemptStartBalls = 0;  // balls when this try started
    private int chaseTries = 0;
    private int volleys = 0;
    private int pollenInUpCell = 0;
    /** Tips so far this match (pretend, seen by the camera, or guessed with the camera lost). */
    private int tips = 0;
    private Pose chaseTarget = null;
    private int chaseStartBalls = 0;

    // plan
    private AutoSettings settings = new AutoSettings();
    private FieldMap map;
    private Zone partnerZone;
    /** Starts when the match starts. */
    private ElapsedTime matchClock = null;
    private Pose lockedPark = null;

    // state
    private Step step = Step.DELAY;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private String why = "starting";
    private int tripsDone = 0;
    private boolean shotIsFromTrip = false;
    private Flower currentFlower = null;
    /** Match time each flower was found empty. */
    private final Map<Flower, Double> emptyAt = new EnumMap<>(Flower.class);
    private final Map<Flower, Integer> visits = new EnumMap<>(Flower.class);
    private final ElapsedTime replanTimer = new ElapsedTime();
    private final ElapsedTime sinceTipTimer = new ElapsedTime();
    private boolean tippedOnce = false;
    private boolean shortcutBanned = false;   // blocked under the hive once, so not again this match
    private int loggedPlan = 0;
    private Cell shootCell = Cell.AUDIENCE;
    /** Where the preloads were shot from (for the "same spot" menu choice). */
    private Pose homeSpot = null;
    /** The shooting spot it's driving to now. */
    private Pose shootTarget = null;
    /** Spots where the shot was blocked. It won't pick near them again. */
    private final List<Point> blockedShootSpots = new ArrayList<>();
    private int shotBlockedCount = 0;

    /** Smart spot picker: grid spacing (in), and seconds of cost per inch off the ideal distance. */
    public static double SPOT_GRID_IN = 6;
    public static double RANGE_PENALTY_SEC_PER_IN = 0.01;
    /** Seconds of cost per degree off straight-on (side shots miss more). */
    public static double ANGLE_PENALTY_SEC_PER_DEG = 0.01;
    /** No shooting this close to a flower or the garden (the robot would be against the wall). */
    public static double NO_SHOOT_NEAR_PICKUP_IN = 18;
    /** Never pick a spot within this distance of one where the shot was blocked. */
    public static double BLOCKED_SPOT_RADIUS_IN = 14;
    private boolean useBackupSpot = false;
    private boolean firing = false;
    private int volleyStartShots = 0;   // shots counted when this volley started
    private String parkReason = null;   // why it went to park, kept on screen
    private boolean forceFire = false;
    private int jamRetries = 0;

    // Camera lost
    private final ElapsedTime frameTimer = new ElapsedTime();
    private boolean blind = false;          // aiming from odometry at a known spot
    private boolean blindForcedTip = false; // the up cell is a guess we gave the tracker
    private boolean blindHolding = false;   // no turret encoder, so the robot turns to aim
    private int volleyStartBalls = -1;      // balls when this volley started
    private int pollenSinceTip = 0;         // pollen shot into the current up cell
    private Cell lastUpCell = null;
    private final ElapsedTime noTagTimer = new ElapsedTime();
    private final ElapsedTime noGrabTimer = new ElapsedTime();
    private final ElapsedTime creepMovingTimer = new ElapsedTime();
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
        plow = new Plow(hardwareMap);   // folds up now, in INIT
        shooter.setOutputsEnabled(!pretend());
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
                    menuFailed = true;   // run on the defaults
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

            telemetry.addLine(title() + " is ready.");
            if (menuFailed) telemetry.addLine("The menu crashed, so it's using the default settings.");
            if (pretend()) telemetry.addLine("Pretend mode: only the drive and turret move. Tip: " + settings.pretendTip);
            telemetry.addLine();
            telemetry.addData("Plan", settings.plan());
            telemetry.addData("Pedro", pedro ? "ready, start spot set" : "not set up, will only shoot preloads from here");
            telemetry.addData("Camera", tracker.hasTarget()
                    ? "sees the " + settings.alliance + " hive"
                    : "can't see our hive (wrong alliance, or out of view?)");
            telemetry.addData("Start side", startSideCheck());
            telemetry.addData("Turret", turret.hasEncoder() ? "servo set up" : "NOT SET UP, run TurretServoTune. It stays still");
            telemetry.addData("Camera tilt", ballFinder.tiltStatus() + (ballFinder.canSeeFloor() ? ", can look for loose balls" : ", no loose-ball search"));
            telemetry.addData("Shot table", (table.isLoadedFromFile() ? "saved, " : "defaults, ") + table.describe());
            telemetry.addLine();
            telemetry.addLine("Point the turret straight forward. Restart the OpMode to change the menu.");
            telemetry.update();
        }
        if (!applied) {               // start was pressed before the menu was finished
            try { settings = AutoSettings.from(prompter); } catch (Exception e) { settings = new AutoSettings(); }
            applyPlan(pedro);
        }
        if (isStopRequested()) return;

        // ================= RUN =================
        matchClock = new ElapsedTime();
        shooter.setSpinning(true);    // keep the launcher spinning so shots don't wait for it
        enter(Step.DELAY, settings.startDelaySec > 0 ? "start delay " + settings.startDelaySec + " s" : "go");

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            // ---- sense ----
            if (pedro) { follower.update(); drive.update(); }
            motion.update();
            tracker.update();
            // The turret tracks in pretend mode too: it can't shoot anything, and it shows the aim works.
            turret.update(tracker, motion, 0);
            shooter.setTargetRpm(solver.update(tracker, turret, motion));
            if (tracker.isNewFrame()) frameTimer.reset();
            if (pedro && !pretend()) updateBlind();
            if (tracker.getUpCell() != lastUpCell) {
                if (lastUpCell != null && tracker.getUpCell() != null && !pretend()) tips++;   // the camera saw a tip
                lastUpCell = tracker.getUpCell();
                pollenSinceTip = 0;
            }

            // ---- decide ----
            if (pedro && mustParkNow()) {
                enter(Step.PARK, String.format(Locale.US, "%.1f s left and parking takes %.1f s",
                        timeLeft(), parkCost()));
            }
            if (pedro) drive.setShortcutAllowed(shortcutOk());
            runStep(pedro);
            if (pedro) checkPlowExit();
            if (pedro && drive.planCount() != loggedPlan) {   // log each route under the hive once
                loggedPlan = drive.planCount();
                if (drive.lastUsedShortcut()) note("route: " + drive.note());
            }

            // ---- act ----
            shooter.setFeeding(firing);
            shooter.update();
            if (!pretend()) balls.update(shooter);
            if (pedro) PoseStorage.save(follower.pose(), turret.getAngleDeg());   // teleop starts here

            if (telemetryTimer.milliseconds() > 100) {
                telemetryTimer.reset();
                showTelemetry(pedro);
            }
        }

        // ---- end: save the spot for teleop and write the log ----
        if (pedro) PoseStorage.save(follower.pose(), turret.getAngleDeg());
        turret.stop();
        shooter.stop();
        saveLog();
    }

    /**
     * Double-checks the start spot with the camera: from the audience wall the audience cell's
     * tags are closer than the far cell's, and from the rear wall it's the other way around.
     */
    private String startSideCheck() {
        HiveTracker.CellView a = tracker.view(Cell.AUDIENCE), f = tracker.view(Cell.FAR);
        if (Double.isNaN(a.rangeIn) || Double.isNaN(f.rangeIn)) {
            return "can't check (camera doesn't see both cells)";
        }
        boolean looksAudience = a.rangeIn < f.rangeIn;
        boolean chose = settings.start == AutoSettings.StartSpot.AUDIENCE_WALL;
        String seen = looksAudience ? "audience side" : "rear side";
        return looksAudience == chose ? "OK, " + seen
                : "WRONG? The camera thinks we're on the " + seen + ". Check the start spot in the menu.";
    }

    private void applyPlan(boolean pedro) {
        tracker.setAlliance(settings.alliance);
        PoseStorage.alliance = settings.alliance;   // drive starts on the same alliance
        map = new FieldMap(settings.alliance);
        double[] hive = map.hiveCenter();
        turret.setHiveFieldPosition(hive[0], hive[1]);
        partnerZone = map.partnerZone(settings.partnerSide);
        if (pedro) {
            follower.setPose(map.start(settings.start));
            drive.setMaxPower(settings.speed.maxPower);
            drive.addObstacle(map.frameZone());          // the solid side of the hive frame
            drive.setShortcutZone(map.underHiveZone());  // under the hive is allowed only when it's faster
            drive.addObstacle(partnerZone);
        }
    }

    // ================= STEPS =================

    private void runStep(boolean pedro) {
        switch (step) {
            case DELAY:
                if (stepTimer.seconds() >= settings.startDelaySec) {
                    shootCell = upCell();
                    // The start spot is already a good shot, so shoot the preloads without moving.
                    if (!pedro || settings.preloadShot == PreloadShot.FROM_START)
                        enter(Step.SHOOT, "shooting preloads from the start spot");
                    else if (smartMode()) goShoot("preloads, picking the best spot");
                    else goShoot("preloads, driving closer first");
                }
                break;

            case DRIVE_TO_SHOOT:
                shooter.setIntaking(true);   // keep the balls in while driving
                // The hive tipped on the way, so head for the new up cell's spot.
                if (tipMovesUs()) {
                    goShoot("hive tipped, " + upCell() + " is up, switching spots");
                    break;
                }
                if (drive.isStuck()) { handleStuck(); break; }
                // Shoot-on-the-move mode fires as soon as the robot is anywhere with a good shot.
                if (settings.shootSpot == AutoSettings.ShootSpot.SMART_MOVING
                        && goodShotFrom(follower.pose().x(), follower.pose().y(), shootCell) && readyToFire()) {
                    enter(Step.SHOOT, "good shot from here, firing on the move");
                    break;
                }
                if (drive.distanceToTarget() < SHOOT_ON_ARRIVAL_IN && readyToFire()) {
                    enter(Step.SHOOT, "aimed and at speed, firing as it arrives");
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
                // Re-check now and then: after a tip, another flower might be faster.
                if (replanTimer.seconds() > REPLAN_EVERY_SEC && drive.distanceToTarget() > 18) {
                    replanTimer.reset();
                    Flower best = bestFlower();
                    if (best != null && best != currentFlower
                            && tripCost(currentFlower) - tripCost(best) > SWITCH_GAIN_SEC) {
                        String from = String.valueOf(currentFlower);
                        currentFlower = best;
                        drive.goTo(map.flowerApproach(best), settings.speed.maxPower, !Plow.usedAt(best));
                        note("switched from " + from + " to " + best + ", faster with " + upCell() + " up");
                    }
                }
                if (drive.distanceToTarget() < INTAKE_EARLY_IN) shooter.setIntaking(true);
                if (drive.arrived()) {
                    attemptStartBalls = balls.balls();
                    startCreep(map.flower(currentFlower), INTAKE_POWER, "creeping into " + currentFlower);
                }
                break;

            case PLOW_DOWN:
                // Stopped out in front of the flower, waiting for the plow to fold down.
                shooter.setIntaking(true);
                if (plow.isSettled()) {
                    drive.goTo(creepTarget, creepPower);
                    enter(Step.INTAKE, creepWhy + ", plow down");
                }
                break;

            case INTAKE:
                runIntake();
                break;

            case PLOW_OUT:
                // Done at the flower: back straight out with the plow down, fold it up, then go on
                // to whatever the auto had picked next.
                shooter.setIntaking(true);
                if (!plowRaising) {
                    // Fold only once really out (CLEAR_IN back from the deepest point). Slowing down
                    // or "stuck" is the plow dragging, still in the flower: back out harder instead.
                    double backed = follower.pose().distance(plowDeep);
                    if (backed >= RobotSettings.PLOW_CLEAR_IN || stepTimer.seconds() > RobotSettings.PLOW_BACK_OUT_MAX_SEC) {
                        if (backed < RobotSettings.PLOW_CLEAR_IN) note(String.format(Locale.US, "only got %.0f in out of the flower, lifting the plow anyway", backed));
                        drive.holdHere();
                        plow.up();
                        plowRaising = true;
                    } else if (!plowPushing && (drive.isStuck() || drive.stoppedShort() || !drive.isDriving())) {
                        plowPushing = true;
                        drive.goTo(Plow.backOutTarget(plowDeep, plowHeading), RobotSettings.PLOW_BACK_OUT_PUSH_POWER);
                    }
                } else if (plow.isSettled()) {
                    plowRaising = false;
                    if (afterPlowTarget == null) drive.holdHere();
                    else drive.goTo(afterPlowTarget, afterPlowPower, afterPlowPass);
                    enter(afterPlowStep, "plow up, going on to " + afterPlowStep);
                }
                break;

            case RETRY_INTAKE:
                // Backed out. Now line up again and creep back in.
                shooter.setIntaking(true);
                // A ball can come in while backing out, which counts.
                if (balls.balls() > attemptStartBalls) {
                    shotIsFromTrip = true;
                    goShoot("got a ball while backing out (" + balls.balls() + "), going to shoot");
                    break;
                }
                if (drive.isStuck()) { handleStuck(); break; }
                if (drive.arrived()) {
                    creepDone = false;
                    lastGrabs = balls.grabsTotal();
                    attemptStartBalls = balls.balls();
                    startCreep(retryPose(currentFlower, intakeTry), INTAKE_POWER * RETRY_CREEP_SCALE,
                            "creeping into " + currentFlower + " again (try " + (intakeTry + 1)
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
                    note("planned a way around the block");
                }
                break;

            case PARK:
                firing = false;
                shooter.setIntaking(false);
                shooter.setSpinning(false);
                if (!pedro) { enter(Step.DONE, "no Pedro, can't drive to park"); break; }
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

        // The hive tipped while we're here.
        if (pedro && !firing && tipMovesUs()) {
            goShoot("hive tipped, moving to the " + upCell() + " spot");
            return;
        }

        // Done when the count hits zero.
        if (balls.isEmpty()) { shotDone("all balls shot"); return; }

        // Tags hidden, maybe a robot in the way.
        if (tracker.hasTarget()) noTagTimer.reset();
        if (blind) {
            if (!firing) runBlindAim();          // camera lost: stay put, don't look for other spots
        } else if (!firing && noTagTimer.seconds() > BLOCKED_SEC) {
            if (!pedro) { why = "can't see the hive, waiting"; return; }
            IfShotBlocked plan = settings.ifShotBlocked;
            if (smartMode() && plan == IfShotBlocked.BACKUP_SPOT && shotBlockedCount < 2) {
                shotBlockedCount++;
                blockedShootSpots.add(new Point(follower.pose().x(), follower.pose().y()));
                goShoot("shot blocked, picking another spot (" + shotBlockedCount + ")");
                return;
            }
            if (plan == IfShotBlocked.BACKUP_SPOT && !useBackupSpot) {
                useBackupSpot = true;
                goShoot("shot blocked, trying the backup spot");
                return;
            }
            if (plan == IfShotBlocked.SKIP) { shotDone("shot blocked, skipping it with " + balls.balls() + " balls"); return; }
            // Shoot anyway (or the backup was blocked too): aim from odometry.
            if (turret.getState() == Turret.State.ODOMETRY && shooter.isReadyToFeed()) {
                forceFire = true;
                why = "shot blocked, aiming from odometry and firing";
            }
        }

        // Start firing only when everything is ready. Once started, only a tipping hive pauses it.
        if (!firing) {
            if (readyToFire() || (forceFire && shooter.isReadyToFeed())) {
                firing = true;
                balls.resetShotTimer();
                volleyStartShots = balls.shotsTotal();
                if (volleyStartBalls < 0) volleyStartBalls = balls.balls();
            }
        } else if (hiveUnsafe && !forceFire) {
            firing = false;
            why = "hive is tipping, paused";
        }

        // Balls went out and then none for VOLLEY_DONE_SEC: the volley is over, whatever the count says.
        int shotThisVolley = balls.shotsTotal() - volleyStartShots;
        if (firing && shotThisVolley > 0 && balls.secSinceShot() > VOLLEY_DONE_SEC) {
            balls.set(0);
            shotDone("shot " + shotThisVolley + ", no more coming out");
            return;
        }
        // Gate open but nothing is coming out.
        if (firing && shotThisVolley == 0 && balls.secSinceShot() > NO_SHOT_SEC) {
            if (!JAM_CLEAR) {
                balls.set(0);
                shotDone("nothing came out, counting the robot as empty");
            } else if (jamRetries < MAX_JAM_RETRIES) {
                jamRetries++;
                enter(Step.JAM_CLEAR, "no shot, clearing a jam (" + jamRetries + " of " + MAX_JAM_RETRIES + ")");
            } else {
                balls.set(0);
                shotDone("still no shots after " + MAX_JAM_RETRIES + " jam clears, assuming empty");
            }
        }
    }

    private void runIntake() {
        shooter.setIntaking(true);
        if (pretend()) { runPretendIntake(); return; }
        if (!creepDone && inFlower()) { creepDone = true; noGrabTimer.reset(); }
        if (balls.grabsTotal() != lastGrabs) { lastGrabs = balls.grabsTotal(); noGrabTimer.reset(); }

        // Short on time: shoot what we have instead of waiting for a full load.
        if (balls.balls() > 0) {
            Pose spot = shootSpotFor(upCell(), false, follower.pose());
            double finish = drive.estimateFromHere(spot) + SHOOT_EST_SEC
                    + drive.estimateSec(spot, parkPose()) + settings.parkMarginSec;
            if (timeLeft() < finish + 0.5) {
                shotIsFromTrip = true;
                goShoot(String.format(Locale.US, "only %.1f s left, shooting the %d we have", timeLeft(), balls.balls()));
                return;
            }
        }
        if (TRUST_GRAB_COUNT && balls.isFull()) {
            markEmpty(currentFlower);   // took a full load, so count it as used up
            shotIsFromTrip = true;
            goShoot("full (" + balls.balls() + "), going to shoot");
            return;
        }
        if (creepDone && noGrabTimer.seconds() > PICKUP_DWELL_SEC && !TRUST_GRAB_COUNT) {
            // Grab counting isn't tuned, so a count of 0 can't be trusted: assume it got some and
            // go shoot. The volley ends by itself when nothing more comes out.
            int v = visits.containsKey(currentFlower) ? visits.get(currentFlower) + 1 : 1;
            visits.put(currentFlower, v);
            if (v >= VISITS_PER_FLOWER) markEmpty(currentFlower);
            if (balls.balls() == 0) balls.set(ASSUMED_BALLS_PER_PICKUP);
            shotIsFromTrip = true;
            goShoot(String.format(Locale.US, "done at %s (visit %d of %d), going to shoot what it picked up",
                    currentFlower, v, VISITS_PER_FLOWER));
            return;
        }
        if (creepDone && noGrabTimer.seconds() > FLOWER_EMPTY_SEC) {
            // Try again before deciding the flower is empty.
            boolean gotNothing = balls.balls() == attemptStartBalls;
            if (gotNothing && retryIntake("got nothing at " + currentFlower)) return;
            if (!gotNothing && intakeTry == 0 && !balls.isFull()
                    && retryIntake("only got " + balls.balls() + " at " + currentFlower + ", trying for more")) return;
            markEmpty(currentFlower);
            if (balls.balls() > 0) {
                shotIsFromTrip = true;
                goShoot(currentFlower + " ran out with " + balls.balls() + " in, going to shoot");
            } else if (settings.ifFlowerEmpty == IfFlowerEmpty.SEARCH_BALLS && !pretend() && ballFinder.canSeeFloor()) {
                drive.holdHere();
                ballFinder.lookAtFloor();
                chaseTries = 0;
                enter(Step.SEARCH, currentFlower + " is empty, looking for loose balls");
            } else if (settings.ifFlowerEmpty == IfFlowerEmpty.PARK) {
                goPark(currentFlower + " is empty, parking (menu choice)");
            } else {
                nextTripOrPark(currentFlower + " is empty");
            }
        }
    }

    /**
     * True once the robot is in the flower: Pedro got there, or the robot stopped against the
     * flower, or it has crept for CREEP_MAX_SEC. In the last two cases it holds where it is, so it
     * doesn't keep pushing and twitching against the flower.
     */
    private boolean inFlower() {
        if (drive.arrived()) return true;
        if (follower.velocity().linSpeed() > CREEP_STOPPED_SPEED) creepMovingTimer.reset();
        boolean stopped = stepTimer.seconds() > 0.5 && creepMovingTimer.seconds() > CREEP_STOPPED_SEC;
        if (stopped || drive.isStuck() || stepTimer.seconds() > CREEP_MAX_SEC) {
            drive.holdHere();
            note(stopped ? "stopped against " + currentFlower + ", holding here" : "crept long enough into " + currentFlower + ", holding here");
            return true;
        }
        return false;
    }

    /** Pretend shot: once the robot is stopped at the spot, every ball counts as fired. */
    private void runPretendShoot(boolean pedro) {
        if (pedro && tipMovesUs()) {
            goShoot("hive tipped, moving to the " + upCell() + " spot");
            return;
        }
        if (!readyToFire()) { why = "stopping at the shooting spot (pretend)"; return; }
        int n = balls.balls();
        while (!balls.isEmpty()) balls.pretendShot();
        volleys++;
        String tip = "";
        int tipAfter = settings.pretendTip.afterVolley;
        boolean tipNow;
        if (tipAfter < 0) {                       // realistic: count pollen in the up cell
            pollenInUpCell += n;
            tipNow = pollenInUpCell >= pollenToTip();
        } else {
            tipNow = !pretendTipped && tipAfter > 0 && volleys >= tipAfter;
        }
        if (tipNow) {
            pretendTipped = true;
            tippedOnce = true;
            sinceTipTimer.reset();
            Cell now = upCell() == Cell.FAR ? Cell.AUDIENCE : Cell.FAR;
            tracker.forceUpCell(now);
            int need = pollenToTip();
            int extra = tipAfter < 0 ? pollenInUpCell - need : 0;   // these land in the new up cell
            tip = String.format(Locale.US, ". %d pollen tipped the hive (+20), %s cell is up%s",
                    need, now, extra > 0 ? String.format(Locale.US, ", %d already in it", extra) : "");
            tips++;
            pollenInUpCell = Math.max(0, extra);
        } else if (tipAfter < 0) {
            tip = String.format(Locale.US, " (%d of %d pollen to tip)", pollenInUpCell, pollenToTip());
        }
        shotDone("pretend shot " + n + " (volley " + volleys + ")" + tip);
    }

    /** Pretend intake: once the robot reaches the flower, it takes what the flower has. */
    private void runPretendIntake() {
        if (!inFlower()) { why = "creeping into " + currentFlower; return; }
        int left = pretendFlowerBalls.containsKey(currentFlower)
                ? pretendFlowerBalls.get(currentFlower) : PRETEND_BALLS_PER_FLOWER;
        int took = 0;
        while (left > 0 && !balls.isFull()) { balls.pretendGrab(); left--; took++; }
        pretendFlowerBalls.put(currentFlower, left);
        if (took == 0 && retryIntake("got nothing at " + currentFlower + " (pretend)")) return;
        if (left == 0) markEmpty(currentFlower);
        if (balls.balls() > 0) {
            shotIsFromTrip = true;
            goShoot("pretend grabbed " + took + " at " + currentFlower + ", have " + balls.balls());
        } else {
            markEmpty(currentFlower);
            if (settings.ifFlowerEmpty == IfFlowerEmpty.PARK) goPark(currentFlower + " is empty, parking");
            else nextTripOrPark(currentFlower + " is empty");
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
            enter(Step.CHASE, String.format(Locale.US, "saw a ball at (%.0f, %.0f), chasing it", ball.x(), ball.y()));
        } else if (stepTimer.seconds() > SEARCH_LOOK_SEC) {
            ballFinder.lookAtHive();
            nextTripOrPark("no loose balls seen");
        }
    }

    /** Drive at the ball with the intake on, moving the target as the camera gets a better look. */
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
            // Got one. Look for another while there's time.
            chaseStartBalls = balls.balls();
            chaseTries = 0;
            drive.holdHere();
            enter(Step.SEARCH, "grabbed a loose ball (" + balls.balls() + " in), looking for more");
        } else if (balls.isFull() || (drive.arrived() && stepTimer.seconds() > 0.5) || stepTimer.seconds() > CHASE_MAX_SEC) {
            if (balls.balls() > 0) { shotIsFromTrip = true; goShoot("done chasing, have " + balls.balls()); }
            else if (chaseTries < MAX_CHASE_RETRIES) {
                chaseTries++;
                drive.holdHere();
                ballFinder.lookAtFloor();
                enter(Step.SEARCH, "missed the ball, looking again (" + chaseTries + " of " + MAX_CHASE_RETRIES + ")");
            }
            else { ballFinder.lookAtHive(); nextTripOrPark("missed the loose ball " + (chaseTries + 1) + " times"); }
        }
    }

    /** Where the robot center goes so the front of the intake lands on the ball. */
    private Pose intakePoseFor(Pose ball) {
        Pose here = follower.pose();
        double dir = Math.atan2(ball.y() - here.y(), ball.x() - here.x());
        double back = FieldMap.INTAKE_FRONT_FROM_CENTER_IN - 1;
        return new Pose(ball.x() - back * Math.cos(dir), ball.y() - back * Math.sin(dir), dir);
    }

    /**
     * After a failed grab: if there's a retry left and time for it plus the rest of the trip and
     * parking, back out and go again. Returns false when it's time to give up on this flower.
     */
    private boolean retryIntake(String reason) {
        if (follower == null || intakeTry >= MAX_INTAKE_RETRIES) return false;
        Pose spot = shootSpotFor(upCell(), false, follower.pose());
        Pose back = backOutPose(currentFlower);
        double need = drive.estimateFromHere(back) + drive.estimateSec(back, map.flower(currentFlower)) + INTAKE_EST_SEC
                + drive.estimateSec(map.flower(currentFlower), spot) + SHOOT_EST_SEC
                + drive.estimateSec(spot, parkPose()) + settings.parkMarginSec;
        if (timeLeft() < need) {
            note(reason + ", no time to retry");
            return false;
        }
        intakeTry++;
        drive.goTo(back, INTAKE_POWER * 1.5);
        enter(Step.RETRY_INTAKE, reason + ", backing out to try again (" + intakeTry + " of " + MAX_INTAKE_RETRIES + ")");
        return true;
    }

    /**
     * Creep into a pickup spot. At a flower that uses the plow it first stops and folds the plow
     * down (PLOW_DOWN), and creeps in at the plow's slower speed.
     */
    private void startCreep(Pose target, double power, String why) {
        if (Plow.usedAt(currentFlower)) {
            double p = RobotSettings.PLOW_CREEP_POWER * (power / INTAKE_POWER);   // keeps the slower retry creep slower
            if (!plow.isDown()) {
                drive.holdHere();
                plow.down();
                plowFlower = currentFlower;
                creepTarget = target;
                creepPower = p;
                creepWhy = why;
                enter(Step.PLOW_DOWN, "folding the plow down at " + currentFlower);
                return;
            }
            power = p;
        }
        drive.goTo(target, power);
        enter(Step.INTAKE, why);
    }

    /**
     * Called every loop. If the plow is down but the auto just left the flower (to shoot, park,
     * search, another flower...), it remembers where it was headed and backs out first (PLOW_OUT).
     */
    private void checkPlowExit() {
        if (!plow.isDown()) return;
        if (step == Step.PLOW_DOWN || step == Step.INTAKE || step == Step.RETRY_INTAKE
                || step == Step.BACK_OFF || step == Step.PLOW_OUT) return;
        afterPlowStep = step;
        afterPlowTarget = drive.getTarget();
        afterPlowPower = drive.getPower();
        afterPlowPass = drive.isPassThrough();
        Flower f = plowFlower != null ? plowFlower : currentFlower;
        plowDeep = follower.pose();
        plowHeading = map.flower(f).heading();
        plowPushing = false;
        drive.goTo(Plow.backOutTarget(plowDeep, plowHeading), RobotSettings.PLOW_BACK_OUT_POWER);
        plowRaising = false;
        step = Step.PLOW_OUT;
        stepTimer.reset();
        note("backing out of " + f + " with the plow down, then " + afterPlowStep);
    }

    /** RETRY_BACK_IN straight back out of the flower. For the garden, back to where the sweep starts. */
    private Pose backOutPose(Flower f) {
        if (f == Flower.GARDEN) {
            Pose st = map.flowerApproach(f);
            return new Pose(st.x() - RETRY_BACK_IN * Math.cos(st.heading()),
                    st.y() - RETRY_BACK_IN * Math.sin(st.heading()), st.heading());
        }
        Pose p = map.flower(f);
        return new Pose(p.x() - RETRY_BACK_IN * Math.cos(p.heading()), p.y() - RETRY_BACK_IN * Math.sin(p.heading()), p.heading());
    }

    /** Retry k (starting at 1): the flower spot shifted and turned by RETRY_PATTERN[k-1]. */
    private Pose retryPose(Flower f, int k) {
        Pose p = map.flower(f);
        double[] r = RETRY_PATTERN[Math.min(k, RETRY_PATTERN.length) - 1];
        double h = p.heading();
        double side = r[0], reach = r[2];
        return new Pose(p.x() + reach * Math.cos(h) - side * Math.sin(h),
                p.y() + reach * Math.sin(h) + side * Math.cos(h), h + Math.toRadians(r[1]));
    }

    // ================= CAMERA LOST =================

    /** The camera counts as lost after CAMERA_DEAD_SEC with no frames, or when it's unplugged. */
    private void updateBlind() {
        boolean dead = !tracker.isConnected() || frameTimer.seconds() > CAMERA_DEAD_SEC;
        if (dead && !blind) {
            blind = true;
            aimBlindAt(upCell());
            note("camera lost, aiming from odometry at the " + upCell() + " cell");
        } else if (!dead && blind) {
            blind = false;
            blindHolding = false;
            turret.setTrackingEnabled(true);
            if (blindForcedTip) { tracker.forceUpCell(null); blindForcedTip = false; }  // let the camera decide again
            note("camera is back, aiming normally");
        }
    }

    /** Point the turret's odometry aim at one cell instead of the middle of the hive. */
    private void aimBlindAt(Cell cell) {
        double[] c = map.cellPosition(cell);
        turret.setHiveFieldPosition(c[0], c[1]);
    }

    /**
     * Aim with the camera lost. The robot is at a known spot, so odometry is enough.
     * With the turret encoder, the turret aims at the up cell. Without it the turret's angle
     * can't be trusted, so the turret stays still and the robot turns instead.
     */
    private void runBlindAim() {
        boolean aimed;
        if (turret.hasEncoder()) {
            turret.setTrackingEnabled(true);
            aimed = turret.getState() == Turret.State.ODOMETRY && Math.abs(turret.getErrorDeg()) < BLIND_AIM_TOL_DEG;
            why = "camera lost, turret aiming from odometry at the " + upCell() + " cell";
        } else {
            turret.setTrackingEnabled(false);
            Pose p = follower.pose();
            double[] c = map.cellPosition(upCell());
            double want = Math.atan2(c[1] - p.y(), c[0] - p.x()) - Math.toRadians(turret.getAngleDeg());
            if (!blindHolding) { follower.hold(new Pose(p.x(), p.y(), want)); blindHolding = true; }
            double err = Math.toDegrees(Math.atan2(Math.sin(want - p.heading()), Math.cos(want - p.heading())));
            aimed = Math.abs(err) < BLIND_AIM_TOL_DEG && Math.abs(follower.velocity().omega) < 0.15;
            why = "camera lost and no turret encoder, turning the robot to the " + upCell() + " cell";
        }
        if (aimed && shooter.isReadyToFeed() && !forceFire) {
            forceFire = true;
            note("camera lost, aimed from odometry, firing");
        }
    }

    // ================= DECISIONS =================

    private void shotDone(String reason) {
        if (homeSpot == null && follower != null) homeSpot = follower.pose();   // where the preloads were shot
        boolean wasBlind = blind;
        if (volleyStartBalls >= 0) {
            pollenSinceTip += Math.max(0, volleyStartBalls - balls.balls());
            volleyStartBalls = -1;
        }
        int need = pollenToTip();
        if (wasBlind && !pretend() && pollenSinceTip >= need) {
            // Can't see the hive, but enough pollen went in to tip it, so guess the other cell is up now.
            Cell now = upCell() == Cell.FAR ? Cell.AUDIENCE : Cell.FAR;
            tracker.forceUpCell(now);
            blindForcedTip = true;
            lastUpCell = now;
            pollenSinceTip -= need;   // the extra balls are in the new up cell
            tips++;
            tippedOnce = true;
            sinceTipTimer.reset();
            aimBlindAt(now);
            reason += String.format(Locale.US, ". Camera lost, but %d pollen went in, so guessing the %s cell is up",
                    need, now);
        }
        firing = false;
        forceFire = false;
        blindHolding = false;
        jamRetries = 0;
        shotBlockedCount = 0;
        useBackupSpot = false;
        if (shotIsFromTrip) tripsDone++;
        shotIsFromTrip = false;
        if (follower == null) { enter(Step.DONE, reason + ". No Pedro, so done"); return; }
        nextTripOrPark(reason);
    }

    /** Go to the fastest flower if there's a trip left and time for it. Otherwise park. */
    private void nextTripOrPark(String reason) {
        if (tripsDone >= settings.trips.count) { goPark(reason + ". All " + tripsDone + " trips done"); return; }
        Flower f = bestFlower();
        if (f == null) { goPark(reason + ". No flowers left to use"); return; }

        Pose spot = shootSpotFor(upCell(), false, follower.pose());
        double need = tripCost(f) + SHOOT_EST_SEC + drive.estimateSec(spot, parkPose()) + settings.parkMarginSec;
        if (timeLeft() < need) {
            goPark(String.format(Locale.US, "%s. A trip to %s takes %.1f s, only %.1f s left",
                    reason, f, need, timeLeft()));
            return;
        }
        currentFlower = f;
        creepDone = false;
        intakeTry = 0;
        lastGrabs = balls.grabsTotal();
        replanTimer.reset();
        drive.goTo(map.flowerApproach(f), settings.speed.maxPower, !Plow.usedAt(f));   // roll through unless the plow has to fold down
        enter(Step.DRIVE_TO_FLOWER, String.format(Locale.US, "%s. Trip %d to %s%s, takes %.1f s, %.1f s left",
                reason, tripsDone + 1, f,
                f == Flower.GARDEN && settings.gardenFirst && tripsDone == 0 ? " (garden first)" : " (fastest)",
                need, timeLeft()));
    }

    /** Seconds to drive to the flower, grab, and drive to the shooting spot for the current up cell. */
    private double tripCost(Flower f) {
        return drive.estimateFromHere(map.flowerApproach(f)) + INTAKE_EST_SEC + Plow.extraSec(f)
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

    /** Picked in the menu, not in the partner's zone, and not found empty. */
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
        ballFinder.lookAtHive();        // shooting needs the camera on the hive
        shootCell = upCell();
        if (follower == null) { enter(Step.SHOOT, reason); return; }
        Pose here = follower.pose();
        shootTarget = smartMode() && !useBackupSpot && !blind   // with the camera lost, use the planned spot
                ? smartSpot(shootCell, here, nextAfterShot())
                : shootSpotFor(shootCell, useBackupSpot, here);
        if (shootTarget.distance(here) < 1) {
            if (!turretReaches(here, shootCell)) {
                // Right spot, but the hive is past the turret's range: turn in place to face it.
                double[] c = map.cellPosition(shootCell);
                follower.hold(new Pose(here.x(), here.y(), Math.atan2(c[1] - here.y(), c[0] - here.x())));
                enter(Step.SHOOT, reason + ", " + shootCell + " up, turning to face the hive and shooting from here");
                return;
            }
            enter(Step.SHOOT, reason + ", " + shootCell + " up, shooting from here");
            return;
        }
        drive.goTo(shootTarget);
        double[] c = map.cellPosition(shootCell);
        enter(Step.DRIVE_TO_SHOOT, String.format(Locale.US, "%s, %s up, driving to (%.0f, %.0f), %.0f in from the cell",
                reason, shootCell, shootTarget.x(), shootTarget.y(),
                Math.hypot(c[0] - shootTarget.x(), c[1] - shootTarget.y())));
    }

    private void goPark(String reason) {
        parkReason = reason;
        ballFinder.lookAtHive();
        lockedPark = parkPose();     // pick once so it doesn't switch back and forth
        drive.goTo(lockedPark);
        enter(Step.PARK, reason + String.format(Locale.US, ", parking at (%.0f, %.0f)", lockedPark.x(), lockedPark.y()));
    }

    private boolean mustParkNow() {
        if (step == Step.PARK || step == Step.PARKED || step == Step.DONE || step == Step.BACK_OFF || step == Step.PLOW_OUT) return false;
        boolean due = timeLeft() <= parkCost();
        if (due) {
            lockedPark = parkPose();
            drive.goTo(lockedPark);
            parkReason = String.format(Locale.US, "out of time: %.1f s left, parking takes %.1f s", timeLeft(), parkCost());
        }
        return due;
    }

    private double parkCost() { return drive.estimateFromHere(parkPose()) + settings.parkMarginSec; }

    /** For NEAREST, whichever park spot is closer to the robot right now. */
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
            shortcutBanned = true;   // robots wait under there, so don't risk it again
            note("blocked under the hive, going around it for the rest of auto");
        }
        drive.markBlockedAhead();
        Pose goingTo = currentTarget();
        if (stuckTarget != null && goingTo != null && stuckTarget.distance(goingTo) < 1) stuckOnTarget++;
        else { stuckTarget = goingTo; stuckOnTarget = 1; }

        if (stuckOnTarget > MAX_STUCK_PER_TARGET && step != Step.PARK) {
            // Give up on this target.
            if (step == Step.DRIVE_TO_FLOWER && currentFlower != null) {
                markEmpty(currentFlower);
                nextTripOrPark("blocked from " + currentFlower + " twice");
            } else if (step == Step.DRIVE_TO_SHOOT) {
                enter(Step.SHOOT, "blocked from the shooting spot twice, shooting from here");
            }
            return;
        }
        resumeStep = step;
        resumeTarget = goingTo;
        drive.backOff(BACK_OFF_IN);
        enter(Step.BACK_OFF, "stuck, maybe a robot in the way. Backing off to go around.");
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
     * Where to shoot from, per the menu. The turret aims at whichever cell is up, so one spot can
     * work for both cells.
     *   SAME_SPOT: where the preloads were shot from, every time
     *   NEAREST:   whichever shooting spot is closest to 'from'
     *   UP_CELL:   the spot in front of the up cell
     * backup picks the backup spot, used when the shot is blocked.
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
     * Picks a shooting spot anywhere on our side. The turret aims and the launcher speed follows
     * the distance, so any spot in range works. It checks every point on a grid (see goodShotFrom)
     * and scores each by the time to get there, plus the time from there to wherever it goes next,
     * plus a small penalty for a worse shot. The robot's current spot is checked too, so if it's
     * already somewhere good it shoots without moving.
     */
    private Pose smartSpot(Cell cell, Pose from, Pose next) {
        double[] c = map.cellPosition(cell);
        Pose best = null;
        double bestCost = Double.MAX_VALUE;
        if (goodShotFrom(from.x(), from.y(), cell)) {
            best = turretReaches(from, cell) ? from : new Pose(from.x(), from.y(), Math.atan2(c[1] - from.y(), c[0] - from.x()));
            bestCost = next == null ? 0 : drive.estimateSec(from, next) - AutoDrive.SETTLE_SEC;
            bestCost += shotPenalty(from.x(), from.y(), c);
        }
        for (double x = FieldMap.WALL_MARGIN_IN; x <= 144 - FieldMap.WALL_MARGIN_IN; x += SPOT_GRID_IN) {
            for (double y = FieldMap.WALL_MARGIN_IN; y <= 144 - FieldMap.WALL_MARGIN_IN; y += SPOT_GRID_IN) {
                if (!goodShotFrom(x, y, cell)) continue;
                // Face the hive: the turret only reaches 45 deg left and 25 deg right.
                Pose p = new Pose(x, y, Math.atan2(c[1] - y, c[0] - x));
                double cost = drive.estimateSec(from, p) + (next == null ? 0 : drive.estimateSec(p, next))
                        + shotPenalty(x, y, c);
                if (cost < bestCost) { bestCost = cost; best = p; }
            }
        }
        return best != null ? best : map.shootSpot(cell, false);
    }

    /** Can the turret point at this cell from pose p without going near the ends of its range? */
    private boolean turretReaches(Pose p, Cell cell) {
        double[] c = map.cellPosition(cell);
        double rel = Math.toDegrees(Math.atan2(c[1] - p.y(), c[0] - p.x()) - p.heading());
        rel = Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(rel)), Math.cos(Math.toRadians(rel))));   // + = left
        return rel < Turret.maxLimitDeg() - TURRET_REACH_MARGIN_DEG && rel > Turret.minLimitDeg() + TURRET_REACH_MARGIN_DEG;
    }

    /** Extra cost in seconds for a worse shot: off the ideal distance, or from the side of the hive. */
    private double shotPenalty(double x, double y, double[] cell) {
        double r = Math.hypot(cell[0] - x, cell[1] - y);
        double[] n = map.faceNormal();
        double cos = ((x - cell[0]) * n[0] + (y - cell[1]) * n[1]) / Math.max(1e-6, r);
        double angleDeg = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, cos))));
        return Math.abs(r - FieldMap.SHOT_IDEAL_RANGE_IN) * RANGE_PENALTY_SEC_PER_IN
                + angleDeg * ANGLE_PENALTY_SEC_PER_DEG;
    }

    /**
     * Can the robot shoot at this cell from (x, y)? It has to be on our half, in range, in front of
     * the tags, not under the hive, not at a pickup spot, not near a blocked spot, and clear of
     * obstacles.
     */
    private boolean goodShotFrom(double x, double y, Cell cell) {
        if (!map.onOurSide(x, y)) return false;
        double[] c = map.cellPosition(cell);
        double dx = x - c[0], dy = y - c[1];
        double r = Math.hypot(dx, dy);
        if (r < FieldMap.SHOT_MIN_RANGE_IN || r > FieldMap.SHOT_MAX_RANGE_IN) return false;
        double[] n = map.faceNormal();
        if ((dx * n[0] + dy * n[1]) / r < Math.cos(Math.toRadians(FieldMap.MAX_TAG_ANGLE_DEG))) return false;
        Point pt = new Point(x, y);
        // Never stop under the hive (robots and falling pollen, and G409 says don't wait there).
        if (drive != null && drive.shortcutZone() != null
                && new CircleZone(pt, FieldMap.ROBOT_WIDTH_IN / 2).isInside(drive.shortcutZone())) return false;
        // Never shoot from a pickup spot (against the wall with the turret aiming backwards).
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

    /** Where it goes after this shot: the next pickup, or park. */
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

    /** Can the next drive go under the hive? The menu has to allow it, it can't have been blocked there, and the hive can't be tipping. */
    private boolean shortcutOk() {
        if (!settings.underHive || shortcutBanned) return false;
        if (tracker.isTipUnsettled()) return false;
        if (tippedOnce && sinceTipTimer.seconds() < UNDER_HIVE_AFTER_TIP_SEC) return false;
        return true;
    }

    private boolean smartMode() {
        return settings.shootSpot == AutoSettings.ShootSpot.SMART || settings.shootSpot == AutoSettings.ShootSpot.SMART_MOVING;
    }

    /**
     * After a tip, does the robot need to drive somewhere? Only if the menu says to follow the up
     * cell and the new cell's spot is somewhere else. Otherwise the turret just aims at the new cell.
     */
    private boolean tipMovesUs() {
        Cell u = upCell();
        if (u == shootCell || !tracker.isTipConfirmed() || settings.ifHiveTips != IfHiveTips.GO_TO_UP_SIDE) return false;
        Pose here = follower.pose();
        boolean moves = shootSpotFor(u, useBackupSpot, here).distance(shootSpotFor(shootCell, useBackupSpot, here)) > 2;
        if (!moves) { shootCell = u; note("hive tipped, " + u + " is up, aiming at it from here"); }
        return moves;
    }

    private boolean readyToFire() {
        if (pretend()) {
            if (follower == null) return true;
            if (settings.shootSpot == AutoSettings.ShootSpot.SMART_MOVING)
                return goodShotFrom(follower.pose().x(), follower.pose().y(), upCell());
            return drive.arrived() && follower.velocity().linSpeed() < PRETEND_SETTLED_SPEED;
        }
        return tracker.isShotAllowed() && turret.isSteadyOnTarget() && shooter.isReadyToFeed();
    }

    /** 3 for the first tip (the up cell starts with 3 nectar), 8 after that. */
    private int pollenToTip() { return tips == 0 ? FIRST_TIP_POLLEN : NEXT_TIP_POLLEN; }

    private Cell upCell() {
        Cell c = tracker.getUpCell();
        return c == null ? Cell.AUDIENCE : c;
    }

    private void enter(Step s, String reason) {
        if (s != Step.SHOOT && s != Step.JAM_CLEAR) firing = false;
        if (s == Step.SHOOT) noTagTimer.reset();
        if (s == Step.INTAKE) creepMovingTimer.reset();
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
        telemetry.addData("Doing", why);
        if (parkReason != null) telemetry.addData("Parked because", parkReason);
        telemetry.addData("Step", "%s for %.1f s", step, stepTimer.seconds());
        telemetry.addData("Time left", pedro
                ? String.format(Locale.US, "%.1f s (parking takes %.1f s)", timeLeft(), parkCost())
                : String.format(Locale.US, "%.1f s", timeLeft()));
        if (pretend()) telemetry.addLine("Pretend mode: intake, feeder and launcher are off. The turret tracks.");
        if (blind) telemetry.addLine("CAMERA LOST. Aiming from odometry at known spots.");
        if (turret.safetyStop() != null) telemetry.addLine("TURRET STOPPED FOR SAFETY: " + turret.safetyStop());
        if (turret.encoderNote() != null) telemetry.addLine(turret.encoderNote());
        if (pedro && partnerZone != null && drive.robotZone().isInside(partnerZone)) {
            telemetry.addLine("IN THE PARTNER'S ZONE.");
        }
        telemetry.addLine();

        telemetry.addData("Plow", plow.describe());
        telemetry.addData("Balls", balls.describe() + (pretend() ? " (pretend)" : ", counted from the motors"));
        telemetry.addData("Trips", "%d of %s, now %s, empty: %s", tripsDone,
                settings.trips.count == 99 ? "max" : String.valueOf(settings.trips.count),
                currentFlower == null ? "-" : currentFlower, emptyAt.isEmpty() ? "none" : emptyAt.keySet());
        if (intakeTry > 0 || chaseTries > 0 || jamRetries > 0) {
            telemetry.addData("Retries", "grab %d of %d, chase %d of %d, jam %d of %d", intakeTry, MAX_INTAKE_RETRIES,
                    chaseTries, MAX_CHASE_RETRIES, jamRetries, MAX_JAM_RETRIES);
        }
        telemetry.addLine();

        telemetry.addData("Shot", (firing ? "firing, " : readyToFire() ? "ready, " : "not ready, ") + solver.describe());
        telemetry.addData("Hive", "%s up%s, camera on %s", upCell(), tracker.isTipUnsettled() ? ", tipping" : "",
                tracker.hasTarget() ? tracker.getTargetCell() : "nothing");
        if (pedro) {
            Pose p = follower.pose();
            telemetry.addData("Robot", "x %.1f, y %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Path", "%s (%.0f ms to plan, average %.0f in/s)",
                    drive.note(), drive.lastPlanMs(), drive.learnedAvgSpeed());
            telemetry.addData("Under the hive", "%s%s", shortcutOk() ? "allowed if faster" : "not now",
                    drive.underHive() ? ", under it now" : "");
        }
        telemetry.addData("Floor camera", ballFinder.describe());
        shooter.addTelemetry(telemetry);
        telemetry.update();
    }

    private void saveLog() {
        try {
            StringBuilder sb = new StringBuilder("Plan: " + settings.plan() + "\n");
            for (String line : log) sb.append(line).append('\n');
            File f = new File(AppUtil.ROBOT_DATA_DIR, "auto_log.txt");
            //noinspection ResultOfMethodCallIgnored
            f.getParentFile().mkdirs();
            ReadWriteFile.writeFile(f, sb.toString());
        } catch (Exception ignored) {
        }
    }
}
