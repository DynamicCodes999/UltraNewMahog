package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.RobotSettings;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.math.Pose;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Cell;

/**
 * Every spot the auto can drive to, in Pedro field coordinates: inches from 0 to 144, with the
 * audience wall at y = 0. Headings in this file are in degrees.
 *
 * The hive and flower positions come from the BIOBUZZ field in visualizer.pedropathing.com:
 *   Red hive:    x 46 to 70, y 50 to 96. The tag face is the west side (x 46 to 48.6, y 50 to
 *                91.4), so red shoots from x < 46. The audience cell is the low-y end.
 *   Red flowers: alliance wall (x 0 to 3.8, y 43.7 to 50.4), scoring side (x 43.4 to 50.1,
 *                y 137.7 to 141.5)
 *   Blue is red turned 180 degrees around the field center.
 *
 * The start, shooting and park spots are our own picks and are still placeholders. Plan them in
 * the visualizer and type them in. Only write the red side, blue is worked out from it.
 */
public class FieldMap {

    /** How red turns into blue. The BIOBUZZ field is a 180 degree rotation. */
    public enum Mirror { ROTATE_180, ACROSS_X_CENTER }
    public static Mirror MIRROR = Mirror.ROTATE_180;

    public static double ROBOT_WIDTH_IN = 18, ROBOT_LENGTH_IN = 18;

    // ---------- RED: from the field (visualizer) ----------
    /** The whole hive block to keep out of: minX, minY, maxX, maxY, from the visualizer. */
    public static double[] HIVE_RECT = {46, 50, 70, 96};
    /**
     * The hive frame (manual 9.6.1): two A-frame sides, 49.46 in apart and 38.95 in deep at the
     * floor, centered on the field. A side's foot bar and legs are solid and can't be driven over.
     * The floor between the two sides is open, so robots can drive under the hives.
     */
    public static double[] FRAME_SIDE_RECT = {46.3, 52, 48.3, 92};
    /** Open floor under our hive (inside the frame, our half). It can drive through but never stops here. */
    public static double[] UNDER_HIVE_RECT = {48.3, 52, 72, 92};
    /** x of the tag face (where the cells are). */
    public static double HIVE_FACE_X = 47.3;
    public static double[] AUDIENCE_CELL = {47.3, 55};                // TODO measure cell centers
    public static double[] FAR_CELL = {47.3, 86.4};

    /**
     * Flower tips (the point that sticks out farthest) and the way the robot faces to intake
     * from each. The intake spot is worked out from these.
     */
    public static double[] FLOWER_ALLIANCE_WALL_TIP = {3.8, 47, 180};
    public static double[] FLOWER_SCORING_SIDE_TIP = {46.75, 137.7, 90};

    /** Robot center to the front edge of the intake, inches. Measure it. */
    public static double INTAKE_FRONT_FROM_CENTER_IN = 7.5;   // measured on the school robot
    /** How far the intake front goes past the flower tip, inches. Raise it if it falls short. */
    public static double FLOWER_REACH_IN = 2;
    /** The approach point is this far back from the intake spot. The robot rolls through it. */
    public static double FLOWER_APPROACH_IN = 10;

    /**
     * The garden (manual 9.3 and 10.3.1) is a 23 in by 2 in strip along the audience wall,
     * starting in our corner (red: x 0 to 23, y 0 to 2). Four 2.8 in pollen sit in a line against
     * the wall from the corner, centered at about x 1.4, 4.2, 7.0 and 9.8.
     *
     * Our intake opening (from Onshape) is about 3.0 in, only 0.2 in wider than a pollen, in the
     * middle of a 16.5 in wide robot. The intake has to line up with each ball almost exactly, and
     * the robot center can't get closer than about 8.3 in to the side wall, so only the outer ball
     * (x 9.8) is easy to reach. The sweep faces the wall (heading 270), lines up on the outer ball
     * and pushes toward the corner. Expect 1 or 2 balls unless the intake gets a wider funnel.
     */
    public static double INTAKE_OPENING_IN = 3.0;
    public static double[] GARDEN_SWEEP_START = {14, 9.5, 270};
    public static double[] GARDEN_SWEEP_END = {9.0, 9.5, 270};

    // ---------- RED: our own picks, still placeholders ----------
    public static double[] START_AUDIENCE_WALL = {56, 9, 90};
    public static double[] START_FAR = {56, 135, 270};

    // Shooting spots for each up cell, west of the hive face with the robot facing east so the
    // turret stays near center. The backups are a different angle in case a robot blocks the main one.
    public static double[] SHOOT_AUDIENCE_UP = {28, 56, 0};
    public static double[] SHOOT_AUDIENCE_UP_BACKUP = {22, 38, 0};
    public static double[] SHOOT_FAR_UP = {28, 88, 0};
    public static double[] SHOOT_FAR_UP_BACKUP = {22, 106, 0};

    /**
     * Parking means at least part of the robot is in our loading zone (manual 10.5). Red's is
     * 11 in deep and 23 in wide on the red alliance wall, about x 0 to 11, y 97 to 120. A and B
     * are its two ends, and "nearest" picks the closer one.
     */
    public static double[] PARK_A = {16, 102, 90};
    public static double[] PARK_B = {16, 115, 270};

    /** The two halves of the red side, for where the partner drives. {minX, minY, maxX, maxY} */
    public static double[] AUDIENCE_HALF = {0, 0, 72, 72};
    public static double[] FAR_HALF = {0, 72, 72, 144};
    // ------------------------------------------------------

    private final Alliance alliance;

    public FieldMap(Alliance alliance) { this.alliance = alliance; }

    public Alliance alliance() { return alliance; }

    /** Turning the field 180 degrees swaps which end is audience and which is far. */
    private boolean swapsEnds() { return alliance == Alliance.BLUE && MIRROR == Mirror.ROTATE_180; }

    /**
     * The red start spot that turns into this one. Blue's far wall start is red's audience wall
     * start turned 180 degrees (it was missing this swap, so blue far wall started from the
     * wrong end of the field).
     */
    public AutoSettings.StartSpot redEquivalent(AutoSettings.StartSpot s) {
        if (!swapsEnds()) return s;
        return s == AutoSettings.StartSpot.AUDIENCE_WALL ? AutoSettings.StartSpot.FAR_WALL : AutoSettings.StartSpot.AUDIENCE_WALL;
    }

    /** Start pose for the wall the robot really starts on (audience wall or far wall). */
    public Pose start(AutoSettings.StartSpot s) {
        boolean near = redEquivalent(s) == AutoSettings.StartSpot.AUDIENCE_WALL;
        return pose(near ? START_AUDIENCE_WALL : START_FAR);
    }

    /** Shooting spot for an up cell (AUDIENCE is the cell nearest the audience wall). */
    public Pose shootSpot(Cell upCell, boolean backup) {
        Cell red = swapsEnds() ? other(upCell) : upCell;
        if (red == Cell.FAR) return pose(backup ? SHOOT_FAR_UP_BACKUP : SHOOT_FAR_UP);
        return pose(backup ? SHOOT_AUDIENCE_UP_BACKUP : SHOOT_AUDIENCE_UP);
    }

    /** Robot pose to intake from flower f, with the intake front FLOWER_REACH_IN past the tip. */
    public Pose flower(AutoSettings.Flower f) {
        if (f == AutoSettings.Flower.GARDEN) return pose(GARDEN_SWEEP_END);
        double[] tip = f == AutoSettings.Flower.SCORING_SIDE ? FLOWER_SCORING_SIDE_TIP : FLOWER_ALLIANCE_WALL_TIP;
        double h = Math.toRadians(tip[2]);
        double back = INTAKE_FRONT_FROM_CENTER_IN - FLOWER_REACH_IN
                + (Plow.usedAt(f) ? RobotSettings.PLOW_STOP_SHORT_IN : 0);   // plow sticks out ahead: stop farther out
        return pose(new double[]{tip[0] - back * Math.cos(h), tip[1] - back * Math.sin(h), tip[2]});
    }

    /** A point FLOWER_APPROACH_IN behind the flower spot, same heading. */
    public Pose flowerApproach(AutoSettings.Flower f) {
        if (f == AutoSettings.Flower.GARDEN) return pose(GARDEN_SWEEP_START);
        Pose p = flower(f);
        return new Pose(p.x() - FLOWER_APPROACH_IN * Math.cos(p.heading()),
                p.y() - FLOWER_APPROACH_IN * Math.sin(p.heading()), p.heading());
    }

    public Pose park(AutoSettings.ParkSpot p) { return pose(p == AutoSettings.ParkSpot.B ? PARK_B : PARK_A); }

    /** Middle of the tag face (between the cells), for odometry aiming. */
    public double[] hiveCenter() {
        Pose p = pose(new double[]{HIVE_FACE_X, (AUDIENCE_CELL[1] + FAR_CELL[1]) / 2, 0});
        return new double[]{p.x(), p.y()};
    }

    public Zone hiveZone() { return rect(HIVE_RECT); }
    /** Our side of the hive frame (foot bar and legs), always off limits. */
    public Zone frameZone() { return rect(FRAME_SIDE_RECT); }
    /** Open floor under our hive, used only when it's clearly faster. */
    public Zone underHiveZone() { return rect(UNDER_HIVE_RECT); }

    // ---------- for picking a shooting spot anywhere ----------
    /** Where a shot can come from: distance to the up cell, and how far to the side of the tag face. */
    public static double SHOT_MIN_RANGE_IN = 30, SHOT_MAX_RANGE_IN = 110, SHOT_IDEAL_RANGE_IN = 60;
    /** Tags are hard to read past this angle from straight in front of the hive face. */
    public static double MAX_TAG_ANGLE_DEG = 55;
    /** Keep the robot center this far from the field walls. */
    public static double WALL_MARGIN_IN = 10;

    /** Field position of a cell. */
    public double[] cellPosition(Cell physical) {
        Cell red = swapsEnds() ? other(physical) : physical;
        double[] c = red == Cell.FAR ? FAR_CELL : AUDIENCE_CELL;
        Pose p = pose(new double[]{c[0], c[1], 0});
        return new double[]{p.x(), p.y()};
    }

    /** Unit direction the tag face points (red: toward x = 0). */
    public double[] faceNormal() {
        Pose a = pose(new double[]{0, 0, 0}), b = pose(new double[]{-1, 0, 0});
        return new double[]{b.x() - a.x(), b.y() - a.y()};
    }

    /** Robot center is on our half (with room for the robot) and away from the walls. */
    public boolean onOurSide(double x, double y) {
        if (x < WALL_MARGIN_IN || x > 144 - WALL_MARGIN_IN || y < WALL_MARGIN_IN || y > 144 - WALL_MARGIN_IN) return false;
        double redX = alliance == Alliance.BLUE ? 144 - x : x;
        return redX < 72 - ROBOT_WIDTH_IN / 2;
    }

    /** The half the partner said they use, or null for none. */
    public Zone partnerZone(AutoSettings.PartnerSide side) {
        if (side == AutoSettings.PartnerSide.NONE) return null;
        boolean audience = side == AutoSettings.PartnerSide.AUDIENCE_HALF;
        if (swapsEnds()) audience = !audience;
        return rect(audience ? AUDIENCE_HALF : FAR_HALF);
    }

    /** Turns a red spot {x, y, headingDeg} into a Pedro pose for our alliance. */
    public Pose pose(double[] red) {
        double x = red[0], y = red[1], h = Math.toRadians(red[2]);
        if (alliance == Alliance.BLUE) {
            if (MIRROR == Mirror.ROTATE_180) { x = 144 - x; y = 144 - y; h = h + Math.PI; }
            else { x = 144 - x; h = Math.PI - h; }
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

    private static Cell other(Cell c) { return c == Cell.FAR ? Cell.AUDIENCE : Cell.FAR; }
}
