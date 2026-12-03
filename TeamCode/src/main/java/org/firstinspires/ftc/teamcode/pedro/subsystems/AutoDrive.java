package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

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
 * Every drive is planned from where the robot is right now, so a bump or a detour doesn't
 * matter. If the straight line is clear it's used as is. Otherwise Marrow Weaver plans a curve
 * around the hive, the partner's zone and any spot where the robot got stuck this match, and if
 * Weaver can't find one it drives the straight line anyway.
 *
 * The open floor under our hive is only used when it saves at least SHORTCUT_MIN_GAIN_SEC and
 * the auto says it's safe right now.
 *
 * isStuck() is true when the robot stops getting closer to the target. Speed doesn't work for
 * this, because when it pushes a box the wheels and odometry jiggle and look like movement.
 *
 * The time estimates (used to check there's time to do something and still park) learn the
 * robot's real average speed from each finished drive.
 */
public class AutoDrive {

    /** Starting guess for the average speed over a drive, in/s. It's learned during the match. */
    public static double START_AVG_SPEED_IN_PER_SEC = 30;
    /** Extra time per drive for speeding up, slowing down and settling. */
    public static double SETTLE_SEC = 0.4;
    /** Close enough to call it arrived even if Pedro is still correcting. */
    public static double ARRIVED_IN = 1.5;
    /** Pass-through points count as reached this far out, so the next path starts while still rolling. */
    public static double PASS_THROUGH_IN = 6;
    /** Rolling through only counts once the heading is this close, so it doesn't cut a turn short. */
    public static double PASS_THROUGH_DEG = 15;
    /** Pushing into something: slower than this (in/s) for STOPPED_SEC means the robot stopped short. */
    public static double STOPPED_SPEED = 1.5;
    public static double STOPPED_SEC = 0.4;
    /** For pass-through points, false slows down into the point (good before a slow creep), and
     *  true arrives at full speed (only good if the next leg is just as fast). */
    public static boolean PASS_THROUGH_NO_BRAKE = false;
    /** Only drive under the hive if it saves this many seconds, since robots wait there. */
    public static double SHORTCUT_MIN_GAIN_SEC = 0.75;
    /** Robot radius plus a margin, for checking whether the straight line is clear. */
    public static double STRAIGHT_CHECK_RADIUS_IN = 11;
    public static double ARRIVED_DEG = 5;
    /** Robot center this far from every wall can turn without a corner hitting it (half the
     *  diagonal of an 18 in robot is 12.7 in). */
    public static double TURN_CLEAR_IN = 16;
    /** Turns smaller than this can happen anywhere, even next to a wall. */
    public static double TURN_NEAR_WALL_MAX_DEG = 20;

    // Stuck means not getting STUCK_PROGRESS_IN closer to the target for STUCK_SEC.
    public static double STUCK_PROGRESS_IN = 1.0;
    public static double STUCK_SEC = 0.6;
    public static double STUCK_MIN_REMAINING_IN = 4;
    /** Size of the no-go circle placed where it got stuck (about half a robot width). */
    public static double STUCK_OBSTACLE_RADIUS_IN = 8;
    /** Forget a blocked spot after this long, since robots move. */
    public static double LEARNED_OBSTACLE_SEC = 6;

    private final Follower follower;
    private final List<Zone> fixedObstacles = new ArrayList<>();
    private final List<Zone> learnedObstacles = new ArrayList<>();
    private final List<Long> learnedAt = new ArrayList<>();
    private double maxPower = 1.0;   // full speed; creeps into flowers pass their own slower power
    private double avgSpeed = START_AVG_SPEED_IN_PER_SEC;

    private Pose target = null;
    private double driveStartDist = 0;
    private final ElapsedTime driveTimer = new ElapsedTime();
    private final ElapsedTime progressTimer = new ElapsedTime();
    private final ElapsedTime movingTimer = new ElapsedTime();
    private double bestDist = Double.MAX_VALUE;
    private boolean usedWeaver = false;
    private Zone shortcutZone = null;
    private boolean shortcutAllowed = false;
    private boolean usedShortcut = false;
    private double lastPlanMs = 0;
    private int planCount = 0;
    private boolean passThrough = false;
    private double lastPower = 1.0;
    private String lastNote = "";

    public AutoDrive(Follower follower) {
        this.follower = follower;
        Weaver.setConfig(new PathConfig()
                .robotWidth(FieldMap.ROBOT_WIDTH_IN)
                .robotHeight(FieldMap.ROBOT_LENGTH_IN)
                .clearance(2));
    }

    public void setMaxPower(double p) { maxPower = p; }
    /** The open floor under our hive, used as a shortcut when allowed. */
    public void setShortcutZone(Zone z) { shortcutZone = z; }
    /** Call before each goTo to say whether this drive can use the shortcut. */
    public void setShortcutAllowed(boolean allowed) { shortcutAllowed = allowed; }
    public Zone shortcutZone() { return shortcutZone; }
    public void addObstacle(Zone z) { if (z != null) fixedObstacles.add(z); }
    public List<Zone> obstacles() {
        // Drop old blocked spots. Whatever was there has probably moved.
        long now = System.nanoTime();
        for (int i = learnedObstacles.size() - 1; i >= 0; i--) {
            if ((now - learnedAt.get(i)) / 1e9 > LEARNED_OBSTACLE_SEC) { learnedObstacles.remove(i); learnedAt.remove(i); }
        }
        List<Zone> all = new ArrayList<>(fixedObstacles);
        all.addAll(learnedObstacles);
        return all;
    }

    public Pose pose() { return follower.pose(); }

    /** Drive to the target from wherever the robot is now, and stop there. */
    public void goTo(Pose target) { goTo(target, maxPower, false); }

    public void goTo(Pose target, double power) { goTo(target, power, false); }

    /**
     * With passThrough it doesn't brake at the end, and arrived() turns true PASS_THROUGH_IN early,
     * so the next path starts while the robot is still moving.
     */
    public void goTo(Pose target, double power, boolean passThrough) {
        this.target = target;
        this.passThrough = passThrough;
        this.lastPower = power;
        Pose from = follower.pose();
        // Only full-speed drives teach the average speed. Slow creeps into a flower would make
        // every later trip look too long, so the auto would park early.
        driveStartDist = power >= maxPower - 1e-6 ? from.distance(target) : 0;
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
                lastNote = safe == null ? "under the hive (only way)"
                        : String.format(java.util.Locale.US, "under the hive saves %.1f s", gainSec);
            }
        } else if (pick == null && fast != null) {
            pick = fast;
        }
        Path path;
        if (pick != null) {
            path = pick.path;
            usedWeaver = !pick.straight;
            if (!usedShortcut) lastNote = pick.straight ? "straight line" : "curving around obstacles";
        } else {
            usedWeaver = false;
            lastNote = "no clear route, driving straight";
            path = straightPath(from, target);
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

    /**
     * A straight drive that turns the short way round, and never turns next to a wall. An 18 in
     * robot sweeps its corners about 12.7 in out from its center when it turns, so with its back
     * against the wall (center 9 in out) any turn hits the wall. If the start or the end is
     * closer than TURN_CLEAR_IN to a wall, it first moves straight out, turns in open floor,
     * then moves straight in to the end, holding its heading near the wall.
     */
    private Path straightPath(Pose from, Pose to) {
        double h0 = from.heading();
        double turn = angleWrap(to.heading() - h0);
        if (Math.abs(Math.toDegrees(turn)) < TURN_NEAR_WALL_MAX_DEG) return line(from, to).linear(h0, h0 + turn);
        Pose a = offWall(from), b = offWall(to);
        // A turn of about 180 degrees is just as short either way, so turn toward where it's driving
        // (halfway through the turn the front points along the drive).
        if (Math.abs(Math.toDegrees(turn)) > 150 && b.distance(a) > 2) {
            double travel = Math.atan2(b.y() - a.y(), b.x() - a.x());
            double other = turn - Math.signum(turn) * 2 * Math.PI;
            if (Math.abs(angleWrap(h0 + other / 2 - travel)) < Math.abs(angleWrap(h0 + turn / 2 - travel))) turn = other;
        }
        double h1 = h0 + turn;
        List<Path> parts = new ArrayList<>();
        if (a.distance(from) > 0.5) parts.add(line(from, a).constant(h0));          // straight out from the wall
        if (b.distance(a) > 2) {                                                   // turn in open floor
            // Two halves, each well under 180 degrees, because Pedro always turns the short way
            // between two headings and would ignore the direction picked above.
            Pose mid = new Pose((a.x() + b.x()) / 2, (a.y() + b.y()) / 2, h0 + turn / 2);
            parts.add(line(a, mid).linear(h0, h0 + turn / 2));
            parts.add(line(mid, b).linear(h0 + turn / 2, h1));
        }
        else if (b.distance(to) > 0.5) parts.add(line(a, to).linear(h0, h1, 0.05)); // turn right away, then go in
        if (b.distance(a) > 2 && b.distance(to) > 0.5) parts.add(line(b, to).constant(h1));  // straight in to the wall
        if (parts.isEmpty()) return line(from, to).linear(h0, h1);
        return parts.size() == 1 ? parts.get(0) : path(parts.toArray(new Path[0]));
    }

    /** The nearest spot at least TURN_CLEAR_IN from every wall. */
    private static Pose offWall(Pose p) {
        double lo = TURN_CLEAR_IN, hi = 144 - TURN_CLEAR_IN;
        double x = Math.max(lo, Math.min(hi, p.x())), y = Math.max(lo, Math.min(hi, p.y()));
        return (x == p.x() && y == p.y()) ? p : new Pose(x, y, p.heading());
    }

    /** A planned route: the Pedro path, its length, and points along it for zone checks. */
    private static class Route {
        Path path; double length; boolean straight; List<Point> samples = new ArrayList<>();
    }

    /** The straight line if it's clear, otherwise a Weaver route, or null if there's no way. */
    private Route plan(Pose from, Pose to, List<Zone> obs) {
        Route r = new Route();
        if (lineClear(from, to, obs)) {
            r.path = straightPath(from, to);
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
            return null;
        }
    }

    /** Does the robot, as a circle, stay clear of every zone along the straight line? */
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
        if (follower.velocity().linSpeed() > STOPPED_SPEED || Math.abs(follower.velocity().omega) > 0.3) movingTimer.reset();
        if (target == null) { progressTimer.reset(); return; }
        double d = follower.pose().distance(target);
        if (d < bestDist - STUCK_PROGRESS_IN) { bestDist = d; progressTimer.reset(); }
    }

    public boolean isDriving() { return target != null && follower.isBusy(); }

    public boolean arrived() {
        if (target == null) return true;
        Pose p = follower.pose();
        double headingErr = Math.abs(Math.toDegrees(angleWrap(p.heading() - target.heading())));
        boolean close = passThrough
                ? p.distance(target) < PASS_THROUGH_IN && headingErr < PASS_THROUGH_DEG
                : p.distance(target) < ARRIVED_IN && headingErr < ARRIVED_DEG;
        // Pedro finishing the path only counts if the robot actually got close. Otherwise it's stuck.
        boolean done = close || (!follower.isBusy() && p.distance(target) < STUCK_MIN_REMAINING_IN);
        if (done && driveStartDist > 12 && driveTimer.seconds() > SETTLE_SEC) {
            // Learn the real average speed slowly, so one odd drive doesn't throw it off.
            double measured = driveStartDist / Math.max(0.1, driveTimer.seconds() - SETTLE_SEC);
            avgSpeed = 0.7 * avgSpeed + 0.3 * Math.max(5, Math.min(80, measured));
            driveStartDist = 0;
        }
        return done;
    }

    /**
     * Driving but not moving, and not there yet: pushed against a wall or a game element a little
     * short of the target. isStuck() misses this when it's within STUCK_MIN_REMAINING_IN.
     */
    public boolean stoppedShort() {
        return target != null && driveTimer.seconds() > 0.7 && movingTimer.seconds() > STOPPED_SEC
                && !arrived();
    }

    /** Distance from the robot to the current target. */
    public double distanceToTarget() {
        return target == null ? 0 : follower.pose().distance(target);
    }

    /** Not getting closer to the target for STUCK_SEC, and not there yet. */
    public boolean isStuck() {
        return target != null && progressTimer.seconds() > STUCK_SEC
                && follower.pose().distance(target) > STUCK_MIN_REMAINING_IN
                && driveTimer.seconds() > STUCK_SEC;
    }

    /**
     * Marks the spot just ahead as blocked so the next plan goes around it. Returns false and marks
     * nothing if the block is at the target, since there's nothing to go around. Then the caller
     * should back off and try the same spot again.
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

    /** Estimated seconds to drive from a to b, from the learned speed plus settling time. */
    public double estimateSec(Pose a, Pose b) {
        return a.distance(b) * 1.15 / avgSpeed + SETTLE_SEC;   // paths are rarely straight
    }

    public double estimateFromHere(Pose b) { return estimateSec(follower.pose(), b); }

    /** Where it's driving to now (null while holding still), with the power and roll-through it was given. */
    public Pose getTarget() { return target; }
    public double getPower() { return lastPower; }
    public boolean isPassThrough() { return passThrough; }

    /** Stop and hold where the robot is. */
    public void holdHere() {
        target = null;
        passThrough = false;
        follower.hold(follower.pose());
    }

    public double learnedAvgSpeed() { return avgSpeed; }
    public boolean lastUsedWeaver() { return usedWeaver; }
    public boolean lastUsedShortcut() { return usedShortcut; }
    /** How long the last route took to plan, in ms. A big number means a pause before it drives. */
    public double lastPlanMs() { return lastPlanMs; }
    /** Goes up by one each goTo, so the auto can log each route once. */
    public int planCount() { return planCount; }
    /** Is any part of the robot under the hive right now? */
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
