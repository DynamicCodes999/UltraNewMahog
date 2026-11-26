package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.math.Pose;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Cell;

/**
 * Every spot the auto can drive to, in Pedro Pathing field coordinates
 * (inches, 0..144, audience wall at y = 0). Heading in DEGREES here.
 *
 * HIVE and FLOWER positions come from the BIOBUZZ field in visualizer.pedropathing.com:
 *   Red hive    block x ~46..70, y ~50..96. Tag face is the WEST side (x 46..48.6, y 50..91.4),
 *               so red shoots from x < 46. Audience cell = low-y end, far cell = high-y end.
 *   Red flowers alliance wall (x 0..3.8, y 43.7..50.4), scoring side (x 43.4..50.1, y 137.7..141.5)
 *   Blue = red rotated 180 degrees around the field center.
 *
 * Start, shooting and park spots are OUR CHOICES and still PLACEHOLDERS: plan them in the
 * visualizer and type them in. Write the RED side only; blue is generated.
 */
public class FieldMap {

    /** How red turns into blue. The BIOBUZZ field is a 180 degree rotation. */
    public enum Mirror { ROTATE_180, ACROSS_X_CENTER }
    public static Mirror MIRROR = Mirror.ROTATE_180;

    public static double ROBOT_WIDTH_IN = 18, ROBOT_LENGTH_IN = 18;

    // ---------- RED: from the field (visualizer) ----------
    /** Whole hive block (keep-out), minX, minY, maxX, maxY. Read off the visualizer field image. */
    public static double[] HIVE_RECT = {46, 50, 70, 96};
    /**
     * The hive FRAME (manual 9.6.1): two A-frame sides, 49.46 in apart and 38.95 in deep at the
     * floor, centered on the field. The side's foot bar + legs are SOLID (can't drive over them).
     * Between the two sides the floor is OPEN: robots can drive under the hives.
     */
    public static double[] FRAME_SIDE_RECT = {46.3, 52, 48.3, 92};
    /** Open floor under OUR hive (inside the frame, our half). OK to drive through, never stop here. */
    public static double[] UNDER_HIVE_RECT = {48.3, 52, 72, 92};
    /** x of the tag face (where the cells are). */
    public static double HIVE_FACE_X = 47.3;
    public static double[] AUDIENCE_CELL = {47.3, 55};                // TODO measure cell centers
    public static double[] FAR_CELL = {47.3, 86.4};

    /**
     * WHERE EACH CELL'S TAG STICKER IS, for the AprilTag position fix (TagPoseFix). RED, {x, y}.
     * BIOBUZZ has NO fixed tags: all 16 are under the hive cells, and a cell sits in a different
     * spot when it's UP vs DOWN (the hive rotates on its pivot). So each cell has two spots.
     * MEASURE them with AutoTest -> "TAG POSITION FIX": put the robot on its start spot, write
     * down what it shows for the up cell, tip the hive by hand, write down the other one.
     * Until TAG_SPOTS_MEASURED is true the fix only SHOWS what it would do (never moves the pose).
     */
    public static boolean TAG_SPOTS_MEASURED = false;
    public static double[] AUDIENCE_TAGS_UP = {47.3, 55}, AUDIENCE_TAGS_DOWN = {47.3, 55};
    public static double[] FAR_TAGS_UP = {47.3, 86.4}, FAR_TAGS_DOWN = {47.3, 86.4};

    /**
     * Flower TIPS (the point of the flower that sticks out the farthest) and the direction the
     * robot faces to intake it. The robot's intake spot is calculated from these.
     */
    public static double[] FLOWER_ALLIANCE_WALL_TIP = {3.8, 47, 180};
    public static double[] FLOWER_SCORING_SIDE_TIP = {46.75, 137.7, 90};

    /** MEASURE: robot center to the front edge of the intake, inches. */
    public static double INTAKE_FRONT_FROM_CENTER_IN = 9;
    /** How far the intake front goes PAST the flower tip to grab balls, inches. Raise if it falls short. */
    public static double FLOWER_REACH_IN = 2;
    /** Approach point this far back from the intake spot; the robot rolls through it without stopping. */
    public static double FLOWER_APPROACH_IN = 10;

    /**
     * GARDEN (game manual 9.3 / 10.3.1): a 23 in x 2 in strip along the AUDIENCE wall, starting in
     * our corner (red: x 0..23, y 0..2). 4 pollen (2.8 in balls) sit in a line against the wall,
     * starting in the corner: centers about x 1.4, 4.2, 7.0, 9.8.
     *
     * OUR INTAKE (from the Onshape model, front view): the opening is about INTAKE_OPENING_IN =
     * 3.0 in, only ~0.2 in wider than a pollen, in the middle of a ~16.5 in wide robot. So:
     *   - the intake must line up with each ball almost exactly, and
     *   - the robot's center can't get closer than ~8.3 in to the side wall, so only the OUTER
     *     ball (x ~9.8) is easy to reach; the corner balls are probably out of reach.
     * The sweep faces the wall (heading 270), lines up on the outer ball and pushes toward the
     * corner. Expect 1-2 balls, not 4, unless the intake gets a wider funnel.
     */
    public static double INTAKE_OPENING_IN = 3.0;
    public static double[] GARDEN_SWEEP_START = {14, 9.5, 270};
    public static double[] GARDEN_SWEEP_END = {9.0, 9.5, 270};

    // ---------- RED: our choices, PLACEHOLDERS ----------
    public static double[] START_AUDIENCE_WALL = {56, 9, 90};
    public static double[] START_FAR = {56, 135, 270};

    // Shooting spots per up cell: WEST of the hive face, robot facing the hive (east) so the
    // turret stays near center. Backups = a different angle if a robot blocks the main spot.
    public static double[] SHOOT_AUDIENCE_UP = {28, 56, 0};
    public static double[] SHOOT_AUDIENCE_UP_BACKUP = {22, 38, 0};
    public static double[] SHOOT_FAR_UP = {28, 88, 0};
    public static double[] SHOOT_FAR_UP_BACKUP = {22, 106, 0};

    /**
     * PARK = robot at least partly in OUR LOADING ZONE (manual 10.5): red = 11 in deep x 23 in
     * wide on the red alliance wall, about x 0..11, y 97..120 (from the visualizer field).
     * A and B = the two ends of the zone; "nearest" picks the closer one.
     */
    public static double[] PARK_A = {16, 102, 90};
    public static double[] PARK_B = {16, 115, 270};

    /** Red side halves for "partner works in". {minX, minY, maxX, maxY} */
    public static double[] AUDIENCE_HALF = {0, 0, 72, 72};
    public static double[] FAR_HALF = {0, 72, 72, 144};
    // ------------------------------------------------------

    private final Alliance alliance;

    public FieldMap(Alliance alliance) { this.alliance = alliance; }

    /** Rotating 180 swaps which physical end is "audience" vs "far" relative to the red layout. */
    private boolean swapsEnds() { return alliance == Alliance.BLUE && MIRROR == Mirror.ROTATE_180; }

    public Pose start(AutoSettings.StartSpot s) {
        boolean near = s == AutoSettings.StartSpot.AUDIENCE_WALL;
        return pose(near ? START_AUDIENCE_WALL : START_FAR);
    }

    /** Shooting spot for a PHYSICAL up cell (AUDIENCE = the cell nearest the audience wall). */
    public Pose shootSpot(Cell upCell, boolean backup) {
        Cell red = swapsEnds() ? other(upCell) : upCell;
        if (red == Cell.FAR) return pose(backup ? SHOOT_FAR_UP_BACKUP : SHOOT_FAR_UP);
        return pose(backup ? SHOOT_AUDIENCE_UP_BACKUP : SHOOT_AUDIENCE_UP);
    }

    /** Robot pose to intake flower f: intake front FLOWER_REACH_IN past the flower tip. */
    public Pose flower(AutoSettings.Flower f) {
        if (f == AutoSettings.Flower.GARDEN) return pose(GARDEN_SWEEP_END);
        double[] tip = f == AutoSettings.Flower.SCORING_SIDE ? FLOWER_SCORING_SIDE_TIP : FLOWER_ALLIANCE_WALL_TIP;
        double h = Math.toRadians(tip[2]);
        double back = INTAKE_FRONT_FROM_CENTER_IN - FLOWER_REACH_IN;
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
    /** Our side of the hive frame (foot bar + legs): always a no-go. */
    public Zone frameZone() { return rect(FRAME_SIDE_RECT); }
    /** Open floor under our hive: a shortcut, used only when it's clearly faster. */
    public Zone underHiveZone() { return rect(UNDER_HIVE_RECT); }

    // ---------- for picking a shooting spot anywhere ----------
    /** Where the shot can come from: distance to the up cell, and how sideways to the tag face. */
    public static double SHOT_MIN_RANGE_IN = 30, SHOT_MAX_RANGE_IN = 110, SHOT_IDEAL_RANGE_IN = 60;
    /** Tags are hard to read past this angle from straight in front of the hive face. */
    public static double MAX_TAG_ANGLE_DEG = 55;
    /** Keep the robot center this far from the field walls. */
    public static double WALL_MARGIN_IN = 10;

    /** Field position of a PHYSICAL cell (AUDIENCE / FAR). */
    public double[] cellPosition(Cell physical) {
        Cell red = swapsEnds() ? other(physical) : physical;
        double[] c = red == Cell.FAR ? FAR_CELL : AUDIENCE_CELL;
        Pose p = pose(new double[]{c[0], c[1], 0});
        return new double[]{p.x(), p.y()};
    }

    /** Field spot of a PHYSICAL cell's tag sticker when that cell is up (or down). */
    public double[] tagSpot(Cell physical, boolean up) {
        Cell red = swapsEnds() ? other(physical) : physical;
        double[] c = red == Cell.FAR ? (up ? FAR_TAGS_UP : FAR_TAGS_DOWN)
                : (up ? AUDIENCE_TAGS_UP : AUDIENCE_TAGS_DOWN);
        Pose p = pose(new double[]{c[0], c[1], 0});
        return new double[]{p.x(), p.y()};
    }

    /** Measured field spot (our alliance's frame) -> the RED numbers to type into this file. */
    public double[] toRed(double x, double y) {
        if (alliance == Alliance.BLUE) {
            if (MIRROR == Mirror.ROTATE_180) return new double[]{144 - x, 144 - y};
            return new double[]{144 - x, y};
        }
        return new double[]{x, y};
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

    /** The PHYSICAL half the partner said they use (null = none). */
    public Zone partnerZone(AutoSettings.PartnerSide side) {
        if (side == AutoSettings.PartnerSide.NONE) return null;
        boolean audience = side == AutoSettings.PartnerSide.AUDIENCE_HALF;
        if (swapsEnds()) audience = !audience;
        return rect(audience ? AUDIENCE_HALF : FAR_HALF);
    }

    /** RED spot {x, y, headingDeg} -> Pedro pose for our alliance. */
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
