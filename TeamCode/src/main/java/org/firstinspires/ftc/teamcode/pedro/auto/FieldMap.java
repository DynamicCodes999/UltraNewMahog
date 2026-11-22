package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.math.Pose;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker.Alliance;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker.Cell;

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
    /** x of the tag face (where the cells are). */
    public static double HIVE_FACE_X = 47.3;
    public static double[] AUDIENCE_CELL = {47.3, 55};                // TODO measure cell centers
    public static double[] FAR_CELL = {47.3, 86.4};

    /** Robot pose to intake each flower (front of robot at the flower). */
    public static double[] FLOWER_ALLIANCE_WALL = {13, 47, 180};
    public static double[] FLOWER_SCORING_SIDE = {46.75, 128, 90};
    public static double FLOWER_APPROACH_IN = 10;

    // ---------- RED: our choices, PLACEHOLDERS ----------
    public static double[] START_AUDIENCE_WALL = {56, 9, 90};
    public static double[] START_FAR = {56, 135, 270};

    // Shooting spots per up cell: WEST of the hive face, robot facing the hive (east) so the
    // turret stays near center. Backups = a different angle if a robot blocks the main spot.
    public static double[] SHOOT_AUDIENCE_UP = {28, 56, 0};
    public static double[] SHOOT_AUDIENCE_UP_BACKUP = {22, 38, 0};
    public static double[] SHOOT_FAR_UP = {28, 88, 0};
    public static double[] SHOOT_FAR_UP_BACKUP = {22, 106, 0};

    public static double[] PARK_A = {16, 16, 90};
    public static double[] PARK_B = {16, 128, 270};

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

    public Pose flower(AutoSettings.Flower f) {
        return pose(f == AutoSettings.Flower.SCORING_SIDE ? FLOWER_SCORING_SIDE : FLOWER_ALLIANCE_WALL);
    }

    /** A point FLOWER_APPROACH_IN behind the flower spot, same heading. */
    public Pose flowerApproach(AutoSettings.Flower f) {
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
