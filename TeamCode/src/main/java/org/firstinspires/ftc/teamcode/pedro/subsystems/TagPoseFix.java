package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Cell;

import java.util.Locale;

/**
 * AprilTag position fix: uses the hive tags to correct where Pedro THINKS the robot is.
 *
 * WHY: odometry (dead wheels) slowly drifts: a little wheel slip on every bump and hard stop.
 * After 30 s that can be 1-3 in, enough to miss shots aimed by odometry or clip the hive frame.
 *
 * THE CATCH IN BIOBUZZ: there are NO fixed AprilTags. All 16 tags are under the hive cells,
 * and the cells move when the hive tips. So we only trust a cell when:
 *   - we KNOW whether it's up or down (camera confirmed recently, or the operator forced it),
 *   - the hive isn't tipping and hasn't just tipped,
 *   - we know where that cell sits in that state (FieldMap.*_TAGS_UP / _DOWN, measured).
 *
 * HOW (each new camera picture):
 *   1. Robot must be STANDING STILL (no blur, no lag error) and the cell 18-90 in away.
 *   2. The camera gives the cell's position relative to the camera. The turret angle WHEN THE
 *      PICTURE WAS TAKEN + the robot heading turn that into a field direction.
 *   3. Known cell spot - that offset = where the camera is -> where the robot center is.
 *   4. Needs FRAMES_NEEDED pictures in a row that agree within AGREE_IN. One odd frame = ignored.
 *   5. If the answer is 0.75..12 in from where Pedro thinks we are, it's saved as a fix.
 *      Bigger = something's wrong (bad read, wrong up/down): ignored, never applied.
 *   6. The fix is applied at a calm moment (autos: right before the next drive starts, so the
 *      robot never jerks mid-shot). Only x and y; heading comes from the odometry IMU, which
 *      barely drifts.
 */
public class TagPoseFix {

    public static boolean ENABLED = true;

    // ---- When to trust a picture ----
    public static double MAX_SPEED_IN_PER_SEC = 2.0;
    public static double MAX_TURN_DEG_PER_SEC = 8.0;
    public static int MIN_TAGS = 2;
    public static double MIN_RANGE_IN = 18, MAX_RANGE_IN = 90;
    public static int FRAMES_NEEDED = 3;
    public static double AGREE_IN = 2.0;

    // ---- What to do with the answer ----
    /** Smaller than this = odometry already agrees, nothing to fix. */
    public static double MIN_FIX_IN = 0.75;
    /** Bigger than this = bad read: ignore. */
    public static double MAX_FIX_IN = 12.0;

    // ---- Where the camera is on the robot (MEASURE) ----
    /** Turret's spin axis from the robot center, inches (+ forward, + left). */
    public static double TURRET_FWD_IN = 0, TURRET_LEFT_IN = 0;
    /** Limelight lens from the turret axis, inches, while the turret faces forward. */
    public static double CAMERA_FWD_OF_TURRET_IN = 0;
    // (sideways offset = Turret.CAMERA_LEFT_OF_SHOOTER_IN, already measured for aiming)

    private final FieldMap map;
    private final double[] histX = new double[8], histY = new double[8];
    private int histN = 0;

    private boolean havePending = false;
    private double pendingDx = 0, pendingDy = 0;
    private int fixesApplied = 0;
    private double lastFixIn = 0;
    private String status = "waiting";

    public TagPoseFix(FieldMap map) { this.map = map; }

    /**
     * Call once per loop after tracker.update() and turret.update().
     * @param pose          where Pedro thinks the robot is now (null = no odometry)
     * @param speedInPerSec robot speed
     * @param turnDegPerSec robot turn rate
     */
    public void update(HiveTracker tracker, Turret turret, Pose pose, double speedInPerSec, double turnDegPerSec) {
        if (!ENABLED) { status = "off"; return; }
        if (pose == null) { status = "no odometry"; return; }
        if (!tracker.isNewFrame()) return;                     // same picture as last loop
        String why = blockReason(tracker, turret, speedInPerSec, turnDegPerSec);
        if (why != null) { status = why; histN = 0; return; }

        // Average every trusted cell in view (usually just one)
        double sx = 0, sy = 0;
        int n = 0;
        for (Cell c : Cell.values()) {
            double[] est = estimate(tracker, turret, pose, c);
            if (est == null) continue;
            sx += est[0];
            sy += est[1];
            n++;
        }
        if (n == 0) { status = "no good cell in view"; histN = 0; return; }
        push(sx / n, sy / n);
        if (histN < FRAMES_NEEDED) { status = "reading (" + histN + "/" + FRAMES_NEEDED + ")"; return; }

        // Recent pictures must agree with each other
        double mx = 0, my = 0;
        for (int i = 0; i < FRAMES_NEEDED; i++) { mx += histX[i]; my += histY[i]; }
        mx /= FRAMES_NEEDED;
        my /= FRAMES_NEEDED;
        for (int i = 0; i < FRAMES_NEEDED; i++) {
            if (Math.hypot(histX[i] - mx, histY[i] - my) > AGREE_IN) { status = "pictures disagree, waiting"; return; }
        }

        double dx = mx - pose.x(), dy = my - pose.y();
        double off = Math.hypot(dx, dy);
        if (off < MIN_FIX_IN) {
            havePending = false;
            status = String.format(Locale.US, "odometry agrees (%.1f in)", off);
        } else if (off > MAX_FIX_IN) {
            havePending = false;
            status = String.format(Locale.US, "IGNORED: tags say %.0f in off (bad read?)", off);
        } else {
            havePending = true;
            pendingDx = dx;
            pendingDy = dy;
            status = String.format(Locale.US, "fix ready: %.1f in%s", off,
                    FieldMap.TAG_SPOTS_MEASURED ? "" : " (NOT applied: tag spots not measured)");
        }
    }

    /** Null if this picture can be trusted for a position fix, else why not. */
    private String blockReason(HiveTracker tracker, Turret turret, double speed, double turnDps) {
        if (!turret.hasEncoder()) return "needs the turret encoder";
        if (speed > MAX_SPEED_IN_PER_SEC || Math.abs(turnDps) > MAX_TURN_DEG_PER_SEC) return "moving";
        if (tracker.getUpCell() == null || !tracker.isTipConfirmed()) return "up/down not confirmed";
        if (tracker.isTipUnsettled()) return "hive tipping";
        return null;
    }

    /** Robot center on the field from one cell, or null if that cell isn't usable. */
    private double[] estimate(HiveTracker tracker, Turret turret, Pose pose, Cell c) {
        HiveTracker.CellView v = tracker.view(c);
        if (!v.centerFrom3d || v.tagCount < MIN_TAGS) return null;
        if (v.rangeIn < MIN_RANGE_IN || v.rangeIn > MAX_RANGE_IN) return null;
        double[] cell = map.tagSpot(c, c == tracker.getUpCell());
        double[] cam = cameraOffsetFromCell(tracker, turret, pose, v);
        // robot center = cell spot - (cell from camera) - (camera from robot center)
        return new double[]{cell[0] - cam[0], cell[1] - cam[1]};
    }

    /**
     * Field vector from the robot CENTER to the cell (camera-to-cell plus where the camera sits).
     */
    private double[] cameraOffsetFromCell(HiveTracker tracker, Turret turret, Pose pose, HiveTracker.CellView v) {
        double h = pose.heading();
        double camYaw = h + Math.toRadians(turret.getAngleDegAt(tracker.getFrameAgeMs()));
        // camera -> cell, camera level frame (right, fwd) -> field
        double cf = v.centerFwdIn, cr = v.centerRightIn;
        double toCellX = cf * Math.cos(camYaw) + cr * Math.sin(camYaw);
        double toCellY = cf * Math.sin(camYaw) - cr * Math.cos(camYaw);
        // robot center -> turret axis (robot frame) and turret axis -> camera (turret frame)
        double tX = TURRET_FWD_IN * Math.cos(h) - TURRET_LEFT_IN * Math.sin(h);
        double tY = TURRET_FWD_IN * Math.sin(h) + TURRET_LEFT_IN * Math.cos(h);
        double cl = Turret.CAMERA_LEFT_OF_SHOOTER_IN;
        double kX = CAMERA_FWD_OF_TURRET_IN * Math.cos(camYaw) - cl * Math.sin(camYaw);
        double kY = CAMERA_FWD_OF_TURRET_IN * Math.sin(camYaw) + cl * Math.cos(camYaw);
        return new double[]{tX + kX + toCellX, tY + kY + toCellY};
    }

    /**
     * Measuring helper: with the robot sitting on a KNOWN spot, where does the camera put this
     * cell's tag sticker on the field? (null if the cell isn't in good view)
     */
    public double[] measureCell(HiveTracker tracker, Turret turret, Pose knownPose, Cell c) {
        HiveTracker.CellView v = tracker.view(c);
        if (!v.centerFrom3d || v.tagCount < MIN_TAGS || !turret.hasEncoder()) return null;
        double[] off = cameraOffsetFromCell(tracker, turret, knownPose, v);
        return new double[]{knownPose.x() + off[0], knownPose.y() + off[1]};
    }

    private void push(double x, double y) {
        for (int i = histX.length - 1; i > 0; i--) { histX[i] = histX[i - 1]; histY[i] = histY[i - 1]; }
        histX[0] = x;
        histY[0] = y;
        histN = Math.min(histN + 1, histX.length);
    }

    /** A fix is waiting and allowed to be used. */
    public boolean hasFix() { return havePending && FieldMap.TAG_SPOTS_MEASURED; }

    /**
     * Use the waiting fix: returns the corrected pose (same heading), or null if there's none.
     * Pass the CURRENT pose; the fix is an offset, so small moves since the reading are fine.
     */
    public Pose takeFix(Pose current) {
        if (!hasFix() || current == null) return null;
        havePending = false;
        histN = 0;
        fixesApplied++;
        lastFixIn = Math.hypot(pendingDx, pendingDy);
        status = String.format(Locale.US, "APPLIED %.1f in", lastFixIn);
        return new Pose(current.x() + pendingDx, current.y() + pendingDy, current.heading());
    }

    public int fixesApplied() { return fixesApplied; }
    public double lastFixIn() { return lastFixIn; }
    public String status() { return status; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("TAG FIX", "%s  (applied %d%s)", status, fixesApplied,
                fixesApplied > 0 ? String.format(Locale.US, ", last %.1f in", lastFixIn) : "");
    }
}
