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
 *  - Stuck detection: the path is running but the robot isn't moving -> isStuck().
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
    public static double ARRIVED_DEG = 5;

    // Stuck = trying to move but speed stays below STUCK_SPEED for STUCK_SEC
    public static double STUCK_SPEED_IN_PER_SEC = 3;
    public static double STUCK_SEC = 0.6;
    public static double STUCK_MIN_REMAINING_IN = 4;
    /** Size of the no-go circle placed where we got stuck. */
    public static double STUCK_OBSTACLE_RADIUS_IN = 10;

    private final Follower follower;
    private final List<Zone> fixedObstacles = new ArrayList<>();
    private final List<Zone> learnedObstacles = new ArrayList<>();
    private double maxPower = 0.6;
    private double avgSpeed = START_AVG_SPEED_IN_PER_SEC;

    private Pose target = null;
    private double driveStartDist = 0;
    private final ElapsedTime driveTimer = new ElapsedTime();
    private final ElapsedTime slowTimer = new ElapsedTime();
    private boolean usedWeaver = false;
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
    public void addObstacle(Zone z) { if (z != null) fixedObstacles.add(z); }
    public List<Zone> obstacles() {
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
        Path path = null;
        usedWeaver = false;
        List<Zone> obs = obstacles();
        if (!obs.isEmpty()) {
            try {
                PathResult r = Weaver.builder()
                        .start(new Point(from.x(), from.y(), from.heading()))
                        .end(new Point(target.x(), target.y(), target.heading()), HeadingPolicy.LOCKED)
                        .obstacles(obs)
                        .build();
                path = PedroPathingConverter.toPath(r);
                usedWeaver = true;
            } catch (Exception e) {
                lastNote = "Weaver failed (" + e.getClass().getSimpleName() + "), straight line";
                path = null;
            }
        }
        if (path == null) path = line(from, target).linear(from.heading(), target.heading());
        path = withSpeed(path, power);
        if (passThrough && follower.algorithm() instanceof Foresight) {
            path = path.with(((Foresight) follower.algorithm()).config.brakeAtEnd.at(false));
        }
        follower.follow(path);
        driveTimer.reset();
        slowTimer.reset();
    }

    private Path withSpeed(Path path, double power) {
        if (follower.algorithm() instanceof Foresight) {
            return path.with(((Foresight) follower.algorithm()).config.maxPathSpeed.at(power));
        }
        return path;
    }

    /** Call once per loop after follower.update(). */
    public void update() {
        if (target == null || !follower.isBusy()) { slowTimer.reset(); return; }
        if (follower.velocity().linSpeed() > STUCK_SPEED_IN_PER_SEC) slowTimer.reset();
    }

    public boolean isDriving() { return target != null && follower.isBusy(); }

    public boolean arrived() {
        if (target == null) return true;
        Pose p = follower.pose();
        double headingErr = Math.abs(Math.toDegrees(angleWrap(p.heading() - target.heading())));
        boolean close = passThrough
                ? p.distance(target) < PASS_THROUGH_IN
                : p.distance(target) < ARRIVED_IN && headingErr < ARRIVED_DEG;
        boolean done = !follower.isBusy() || close;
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

    /** Path running but the robot hasn't moved for STUCK_SEC. */
    public boolean isStuck() {
        return isDriving() && slowTimer.seconds() > STUCK_SEC
                && follower.pose().distance(target) > STUCK_MIN_REMAINING_IN
                && driveTimer.seconds() > STUCK_SEC;
    }

    /** Remember "something is in the way here" so the next Weaver plan goes around it. */
    public void markBlockedAhead() {
        Pose p = follower.pose();
        double dir = target == null ? p.heading() : Math.atan2(target.y() - p.y(), target.x() - p.x());
        double ahead = FieldMap.ROBOT_LENGTH_IN / 2 + STUCK_OBSTACLE_RADIUS_IN;
        learnedObstacles.add(new CircleZone(new Point(p.x() + ahead * Math.cos(dir), p.y() + ahead * Math.sin(dir)),
                STUCK_OBSTACLE_RADIUS_IN));
        if (learnedObstacles.size() > 4) learnedObstacles.remove(0);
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
        driveTimer.reset();
        slowTimer.reset();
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
