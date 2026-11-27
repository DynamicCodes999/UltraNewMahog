package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.weaver.HeadingPolicy;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import java.util.ArrayList;
import java.util.List;

/**
 * Driving for the auto, on top of Pedro Pathing.
 *
 *  - Every drive is planned LIVE from where the robot is right now to the target, so it works
 *    no matter where a bump or a detour left us.
 *  - Marrow Weaver plans around obstacles: the hive, the partner's zone, and any spot where we
 *    got stuck this match. If Weaver can't, it falls back to a straight Pedro line.
 *  - SMOOTH: if the straight line is clear it's used as-is (no planning pause, no wiggles).
 *    Weaver only runs when something is in the way, and its paths are smooth curves.
 *  - SHORTCUT under the hive: the open floor under our hive is allowed only when that route
 *    saves at least SHORTCUT_MIN_GAIN_SEC and the auto says it's safe right now.
 *  - Stuck detection: the robot stops getting CLOSER to the target -> isStuck(). (Speed alone
 *    doesn't work: pushing on a box, the wheels and odometry jiggle and look like movement.)
 *  - Time estimates (for "is there time to do this and still park?") learn the robot's real
 *    average speed from every finished drive.
 */
public class AutoDrive {

    /** Starting guess for average speed over a whole drive, in/s. Learned during the match. */
    public static double START_AVG_SPEED_IN_PER_SEC = 30;
    /** Extra time per drive for speeding up / slowing down / settling. */
    public static double SETTLE_SEC = 0.4;
    /** Close enough to call it arrived even if Pedro is still correcting. */
    public static double ARRIVED_IN = 1.5;
    /** For pass-through points: "arrived" this far out, so the next path starts while still rolling. */
    public static double PASS_THROUGH_IN = 6;
    /** Pass-through points: false = slow down into the point and hand over early (smooth into a
     *  slow creep). true = arrive at full speed (only good if the next leg is just as fast). */
    public static boolean PASS_THROUGH_NO_BRAKE = false;
    /** Only drive under the hive if it saves at least this many seconds (it's riskier: robots). */
    public static double SHORTCUT_MIN_GAIN_SEC = 0.75;
    /** Straight-line check: robot "radius" + margin, inches. */
    public static double STRAIGHT_CHECK_RADIUS_IN = 11;
    public static double ARRIVED_DEG = 5;

    // Stuck = not getting at least STUCK_PROGRESS_IN closer to the target for STUCK_SEC
    public static double STUCK_PROGRESS_IN = 1.0;
    public static double STUCK_SEC = 0.6;
    public static double STUCK_MIN_REMAINING_IN = 4;
    /** Size of the no-go circle placed where we got stuck (about a robot's half-width). */
    public static double STUCK_OBSTACLE_RADIUS_IN = 8;
    /** Forget a "something was in the way here" spot after this long (robots move away). */
    public static double LEARNED_OBSTACLE_SEC = 6;

    private final Follower follower;
    private final List<Zone> fixedObstacles = new ArrayList<>();
    private final List<Zone> learnedObstacles = new ArrayList<>();
    private final List<Long> learnedAt = new ArrayList<>();
    private double maxPower = 0.6;
    private double avgSpeed = START_AVG_SPEED_IN_PER_SEC;

    private Pose target = null;
    private double driveStartDist = 0;
    private final ElapsedTime driveTimer = new ElapsedTime();
    private final ElapsedTime progressTimer = new ElapsedTime();
    private double bestDist = Double.MAX_VALUE;
    private boolean usedWeaver = false;
    private Zone shortcutZone = null;
    private boolean shortcutAllowed = false;
    private boolean usedShortcut = false;
    private double lastPlanMs = 0;
    private int planCount = 0;
    private boolean passThrough = false;
    private String lastNote = "";

    public AutoDrive(Follower follower) {
        this.follower = follower;
        Weaver.setConfig(new PathConfig()
                .robotWidth(FieldMap.ROBOT_WIDTH_IN)
                .robotHeight(FieldMap.ROBOT_LENGTH_IN)
                .clearance(2));
    }

    public void setMaxPower(double p) { maxPower = p; }
    /** The open floor under our hive (a shortcut, not an obstacle, when allowed). */
    public void setShortcutZone(Zone z) { shortcutZone = z; }
    /** Call before each goTo: may this drive use the shortcut right now? */
    public void setShortcutAllowed(boolean allowed) { shortcutAllowed = allowed; }
    public Zone shortcutZone() { return shortcutZone; }
    public void addObstacle(Zone z) { if (z != null) fixedObstacles.add(z); }
    public List<Zone> obstacles() {
        // forget old blocked spots (the robot that was there has probably moved)
        long now = System.nanoTime();
        for (int i = learnedObstacles.size() - 1; i >= 0; i--) {
            if ((now - learnedAt.get(i)) / 1e9 > LEARNED_OBSTACLE_SEC) { learnedObstacles.remove(i); learnedAt.remove(i); }
        }
        List<Zone> all = new ArrayList<>(fixedObstacles);
        all.addAll(learnedObstacles);
        return all;
    }

    public Pose pose() { return follower.pose(); }

    /** Start driving to target from wherever we are now (stops there). */
    public void goTo(Pose target) { goTo(target, maxPower, false); }

    public void goTo(Pose target, double power) { goTo(target, power, false); }

    /**
     * passThrough = true: don't brake at the end. arrived() turns true PASS_THROUGH_IN early so the
     * next path starts while the robot is still moving (no stop-and-go).
     */
    public void goTo(Pose target, double power, boolean passThrough) {
        this.target = target;
        this.passThrough = passThrough;
        Pose from = follower.pose();
        driveStartDist = from.distance(target);
        long t0 = System.nanoTime();
        List<Zone> hard = obstacles();
        List<Zone> safeObs = new ArrayList<>(hard);
        if (shortcutZone != null) safeObs.add(shortcutZone);

        // The safe route never goes under the hive; the fast one may.
        Route safe = plan(from, target, safeObs);
        Route fast = (shortcutAllowed && shortcutZone != null) ? plan(from, target, hard) : null;
        Route pick = safe;
        usedShortcut = false;
        if (fast != null && touches(fast, shortcutZone)) {
            double gainSec = safe == null ? Double.MAX_VALUE : (safe.length - fast.length) * 1.15 / avgSpeed;
            if (gainSec >= SHORTCUT_MIN_GAIN_SEC) {
                pick = fast;
                usedShortcut = true;
                lastNote = safe == null ? "only way: under the hive"
                        : String.format(java.util.Locale.US, "under the hive saves %.1f s", gainSec);
            }
        } else if (pick == null && fast != null) {
            pick = fast;
        }
        Path path;
        if (pick != null) {
            path = pick.path;
            usedWeaver = !pick.straight;
            if (!usedShortcut) lastNote = pick.straight ? "straight line (clear)" : "curving around obstacles";
        } else {
            usedWeaver = false;
            lastNote = "no clear route found: straight line";
            path = line(from, target).linear(from.heading(), target.heading());
        }
        lastPlanMs = (System.nanoTime() - t0) / 1e6;
        planCount++;
        path = withSpeed(path, power);
        if (passThrough && PASS_THROUGH_NO_BRAKE && follower.algorithm() instanceof Foresight) {
            path = path.with(((Foresight) follower.algorithm()).config.brakeAtEnd.at(false));
        }
        follower.follow(path);
        startProgress();
    }

    private void startProgress() {
        driveTimer.reset();
        progressTimer.reset();
        bestDist = target == null ? Double.MAX_VALUE : follower.pose().distance(target);
    }

    /** A planned route: the Pedro path, its length, and its sample points (for zone checks). */
    private static class Route {
        Path path; double length; boolean straight; List<Point> samples = new ArrayList<>();
    }

    /** Straight line if it's clear (no planning pause), otherwise Weaver. null = no route. */
    private Route plan(Pose from, Pose to, List<Zone> obs) {
        Route r = new Route();
        if (lineClear(from, to, obs)) {
            r.path = line(from, to).linear(from.heading(), to.heading());
            r.length = from.distance(to);
            r.straight = true;
            int n = Math.max(2, (int) (r.length / 2));
            for (int i = 0; i <= n; i++) {
                double t = (double) i / n;
                r.samples.add(new Point(from.x() + t * (to.x() - from.x()), from.y() + t * (to.y() - from.y())));
            }
            return r;
        }
        try {
            PathResult w = Weaver.builder()
                    .start(new Point(from.x(), from.y(), from.heading()))
                    .end(new Point(to.x(), to.y(), to.heading()), HeadingPolicy.LOCKED)
                    .obstacles(obs)
                    .build();
            r.path = PedroPathingConverter.toPath(w);
            r.length = w.getPath().approxLength(40);
            r.samples = w.getPath().sample(40);
            r.straight = false;
            return r;
        } catch (Exception e) {
            return null;   // no way around with these obstacles
        }
    }

    /** Does the robot (as a circle) stay clear of every zone along the straight line? */
    private boolean lineClear(Pose a, Pose b, List<Zone> obs) {
        if (obs.isEmpty()) return true;
        double len = a.distance(b);
        int n = Math.max(1, (int) Math.ceil(len / 2));
        for (int i = 0; i <= n; i++) {
            double t = (double) i / n;
            CircleZone c = new CircleZone(new Point(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y())),
                    STRAIGHT_CHECK_RADIUS_IN);
            for (Zone z : obs) if (z != null && c.isInside(z)) return false;
        }
        return true;
    }

    private boolean touches(Route r, Zone z) {
        if (r == null || z == null) return false;
        for (Point p : r.samples) {
            if (new CircleZone(p, FieldMap.ROBOT_WIDTH_IN / 2).isInside(z)) return true;
        }
        return false;
    }

    private Path withSpeed(Path path, double power) {
        if (follower.algorithm() instanceof Foresight) {
            return path.with(((Foresight) follower.algorithm()).config.maxPathSpeed.at(power));
        }
        return path;
    }

    /** Call once per loop after follower.update(). */
    public void update() {
        if (target == null) { progressTimer.reset(); return; }
        double d = follower.pose().distance(target);
        if (d < bestDist - STUCK_PROGRESS_IN) { bestDist = d; progressTimer.reset(); }   // made progress
    }

    public boolean isDriving() { return target != null && follower.isBusy(); }

    public boolean arrived() {
        if (target == null) return true;
        Pose p = follower.pose();
        double headingErr = Math.abs(Math.toDegrees(angleWrap(p.heading() - target.heading())));
        boolean close = passThrough
                ? p.distance(target) < PASS_THROUGH_IN
                : p.distance(target) < ARRIVED_IN && headingErr < ARRIVED_DEG;
        // Pedro finished the path: only "arrived" if it actually got near (else it's stuck)
        boolean done = close || (!follower.isBusy() && p.distance(target) < STUCK_MIN_REMAINING_IN);
        if (done && driveStartDist > 12 && driveTimer.seconds() > SETTLE_SEC) {
            // learn the real average speed (slow average so one weird drive doesn't wreck it)
            double measured = driveStartDist / Math.max(0.1, driveTimer.seconds() - SETTLE_SEC);
            avgSpeed = 0.7 * avgSpeed + 0.3 * Math.max(5, Math.min(80, measured));
            driveStartDist = 0;
        }
        return done;
    }

    /** Distance from the robot to the current target. */
    public double distanceToTarget() {
        return target == null ? 0 : follower.pose().distance(target);
    }

    /** Trying to get somewhere but not getting closer for STUCK_SEC (and not already there). */
    public boolean isStuck() {
        return target != null && progressTimer.seconds() > STUCK_SEC
                && follower.pose().distance(target) > STUCK_MIN_REMAINING_IN
                && driveTimer.seconds() > STUCK_SEC;
    }

    /**
     * Remember "something is in the way here" so the next plan goes around it.
     * Returns false (adds nothing) if the blockage is AT the target: there's nothing to go around,
     * so the caller should just back off and try the same spot again.
     */
    public boolean markBlockedAhead() {
        Pose p = follower.pose();
        double dir = target == null ? p.heading() : Math.atan2(target.y() - p.y(), target.x() - p.x());
        double ahead = FieldMap.ROBOT_LENGTH_IN / 2 + STUCK_OBSTACLE_RADIUS_IN;
        Point c = new Point(p.x() + ahead * Math.cos(dir), p.y() + ahead * Math.sin(dir));
        if (target != null && Math.hypot(target.x() - c.getX(), target.y() - c.getY())
                < STUCK_OBSTACLE_RADIUS_IN + STRAIGHT_CHECK_RADIUS_IN) {
            return false;
        }
        learnedObstacles.add(new CircleZone(c, STUCK_OBSTACLE_RADIUS_IN));
        learnedAt.add(System.nanoTime());
        if (learnedObstacles.size() > 4) { learnedObstacles.remove(0); learnedAt.remove(0); }
        return true;
    }

    /** Back straight away from the blockage a few inches. */
    public void backOff(double inches) {
        Pose p = follower.pose();
        double dir = target == null ? p.heading() : Math.atan2(target.y() - p.y(), target.x() - p.x());
        Pose back = new Pose(p.x() - inches * Math.cos(dir), p.y() - inches * Math.sin(dir), p.heading());
        Pose savedTarget = target;
        follower.follow(withSpeed(line(p, back).constant(p.heading()), maxPower));
        target = back;
        passThrough = false;
        startProgress();
        lastBlockedTarget = savedTarget;
    }
    private Pose lastBlockedTarget = null;
    public Pose lastBlockedTarget() { return lastBlockedTarget; }

    /** Estimated seconds to drive from a to b (learned speed + settle). */
    public double estimateSec(Pose a, Pose b) {
        return a.distance(b) * 1.15 / avgSpeed + SETTLE_SEC;   // 1.15: paths are rarely straight
    }

    public double estimateFromHere(Pose b) { return estimateSec(follower.pose(), b); }

    /** Stop and hold where we are. */
    public void holdHere() {
        target = null;
        passThrough = false;
        follower.hold(follower.pose());
    }

    public double learnedAvgSpeed() { return avgSpeed; }
    public boolean lastUsedWeaver() { return usedWeaver; }
    public boolean lastUsedShortcut() { return usedShortcut; }
    /** How long the last route took to plan, ms (big numbers = a pause before driving). */
    public double lastPlanMs() { return lastPlanMs; }
    /** Goes up by one every goTo (so the auto can log each new route once). */
    public int planCount() { return planCount; }
    /** Is the robot (any part of it) under the hive right now? */
    public boolean underHive() {
        if (shortcutZone == null) return false;
        Pose p = follower.pose();
        return new CircleZone(new Point(p.x(), p.y()), FieldMap.ROBOT_WIDTH_IN / 2).isInside(shortcutZone);
    }
    public String note() { return lastNote; }

    /** Robot footprint at its current pose, for zone checks. */
    public PolygonZone robotZone() {
        PolygonZone z = new PolygonZone(FieldMap.ROBOT_LENGTH_IN, FieldMap.ROBOT_WIDTH_IN);
        Pose p = follower.pose();
        z.setPosition(p.x(), p.y());
        z.setRotation(p.heading());
        return z;
    }

    private static double angleWrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
