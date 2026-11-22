package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.math.Pose;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker.Alliance;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker.Cell;

/**
 * Every spot the auto can drive to, in Pedro Pathing field coordinates:
 * inches, 0..144 on each axis, heading in DEGREES here (converted to radians for Pedro).
 *
 *  !!!  ALL NUMBERS ARE PLACEHOLDERS  !!!
 *  Measure them from the BIOBUZZ field drawings (plan them at visualizer.pedropathing.com)
 *  and type them in. Write the RED side only: BLUE is mirrored automatically.
 *
 * Heading = which way the ROBOT faces. The turret aims by itself, so headings mostly matter for
 * the intake (face the flower) and for fitting in the park zone.
 */
public class FieldMap {

    /** How to turn a RED spot into the BLUE spot. Check against the field drawing. */
    public enum Mirror { ACROSS_X_CENTER, ACROSS_Y_CENTER }
    public static Mirror MIRROR = Mirror.ACROSS_X_CENTER;

    public static double ROBOT_WIDTH_IN = 18, ROBOT_LENGTH_IN = 18;

    // ---------------- RED side, PLACEHOLDERS ----------------
    // Start spots (must match where the robot is placed)
    public static double[] START_NEAR_HIVE = {96, 20, 90};
    public static double[] START_FAR      = {96, 124, 270};

    /** Hive center (for odometry aiming before the camera sees it) and its no-drive circle. */
    public static double[] HIVE_CENTER = {120, 72};
    public static double HIVE_KEEP_OUT_RADIUS_IN = 16;

    // Where to shoot from, per up cell. Backup = a second angle if the main spot is blocked.
    public static double[] SHOOT_AUDIENCE_UP        = {96, 48, 90};
    public static double[] SHOOT_AUDIENCE_UP_BACKUP = {84, 60, 90};
    public static double[] SHOOT_FAR_UP             = {96, 96, 270};
    public static double[] SHOOT_FAR_UP_BACKUP      = {84, 84, 270};

    /**
     * Flowers: {x, y, heading} = where the robot sits to intake (facing the flower).
     * The robot first goes to a point FLOWER_APPROACH_IN behind that, then creeps in.
     */
    public static double[][] FLOWERS = {
            {84, 24, 180},   // flower 1
            {84, 48, 180},   // flower 2
            {84, 96, 180},   // flower 3
            {84, 120, 180},  // flower 4
    };
    public static double FLOWER_APPROACH_IN = 10;

    public static double[] PARK_A = {108, 24, 90};
    public static double[] PARK_B = {108, 120, 270};

    /** Partner zones for "stay out of". Rectangles {minX, minY, maxX, maxY}. */
    public static double[] AUDIENCE_HALF = {72, 0, 144, 72};
    public static double[] FAR_HALF      = {72, 72, 144, 144};
    // --------------------------------------------------------

    private final Alliance alliance;

    public FieldMap(Alliance alliance) { this.alliance = alliance; }

    public Pose start(AutoSettings.StartSpot s) {
        return pose(s == AutoSettings.StartSpot.NEAR_HIVE ? START_NEAR_HIVE : START_FAR);
    }

    public Pose shootSpot(Cell upCell, boolean backup) {
        if (upCell == Cell.FAR) return pose(backup ? SHOOT_FAR_UP_BACKUP : SHOOT_FAR_UP);
        return pose(backup ? SHOOT_AUDIENCE_UP_BACKUP : SHOOT_AUDIENCE_UP);
    }

    public int flowerCount() { return FLOWERS.length; }

    /** Where the robot sits to intake flower n (1-based). */
    public Pose flower(int n) { return pose(FLOWERS[n - 1]); }

    /** A point FLOWER_APPROACH_IN behind the flower spot, same heading. */
    public Pose flowerApproach(int n) {
        Pose f = flower(n);
        return new Pose(f.x() - FLOWER_APPROACH_IN * Math.cos(f.heading()),
                f.y() - FLOWER_APPROACH_IN * Math.sin(f.heading()), f.heading());
    }

    public Pose park(AutoSettings.ParkSpot p) { return pose(p == AutoSettings.ParkSpot.B ? PARK_B : PARK_A); }

    public double[] hiveCenter() {
        Pose p = pose(new double[]{HIVE_CENTER[0], HIVE_CENTER[1], 0});
        return new double[]{p.x(), p.y()};
    }

    public Zone hiveZone() {
        double[] c = hiveCenter();
        return new CircleZone(new Point(c[0], c[1]), HIVE_KEEP_OUT_RADIUS_IN);
    }

    /** The zone the partner said they're using (null = none). */
    public Zone partnerZone(AutoSettings.PartnerSide side) {
        if (side == AutoSettings.PartnerSide.AUDIENCE_HALF) return rect(AUDIENCE_HALF);
        if (side == AutoSettings.PartnerSide.FAR_HALF) return rect(FAR_HALF);
        return null;
    }

    // ---- mirroring ----

    /** RED spot {x, y, headingDeg} -> Pedro pose for our alliance. */
    public Pose pose(double[] red) {
        double x = red[0], y = red[1], h = Math.toRadians(red[2]);
        if (alliance == Alliance.BLUE) {
            if (MIRROR == Mirror.ACROSS_X_CENTER) { x = 144 - x; h = Math.PI - h; }
            else { y = 144 - y; h = -h; }
        }
        return new Pose(x, y, h);
    }

    private Zone rect(double[] r) {
        Pose a = pose(new double[]{r[0], r[1], 0});
        Pose b = pose(new double[]{r[2], r[3], 0});
        double minX = Math.min(a.x(), b.x()), maxX = Math.max(a.x(), b.x());
        double minY = Math.min(a.y(), b.y()), maxY = Math.max(a.y(), b.y());
        return new PolygonZone(new Point(minX, minY), new Point(maxX, minY),
                new Point(maxX, maxY), new Point(minX, maxY));
    }
}
