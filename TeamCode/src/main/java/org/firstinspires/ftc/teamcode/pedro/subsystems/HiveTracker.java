package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/**
 * Reads the Limelight and tracks OUR alliance's HIVE (BIOBUZZ).
 *
 * FIELD (Competition Manual section 9 + FTC SDK 12 tag library)
 *   Each alliance HIVE has two CELLS: audience side and far side. The HIVE tips so only one
 *   CELL faces up; we only ever shoot at the UP cell. Each CELL has 4 AprilTags (36h11,
 *   3.25 in) on its bottom, facing the floor, in a row at -6.5, -2.75, +2.75, +6.5 in:
 *       RED  far 30-33   RED  audience 34-37   BLUE audience 38-41   BLUE far 42-45
 *   Other teams measured up-cell tags ~49.7 in and down-cell tags ~35.5 in above the tiles.
 *
 * WHAT THIS CLASS DOES EACH LOOP
 *   1. Keeps only our alliance's tags, and throws out bad ones (glare / blur):
 *        tiny tags, impossible heights, tags far from the rest of their cell.
 *   2. Finds each cell's CENTER. With 3D on, uses each tag's known spot in the row, so the
 *      aim point is the middle of the cell even when only 1-3 tags are visible.
 *   3. Decides which cell is UP from tag heights (3D). It must see the same answer
 *      FRAMES_TO_CONFIRM times in a row. Up/down heights self-calibrate on each field.
 *   4. Picks the cell to aim at (the UP cell; never switches cells on a single bad frame).
 *   5. Smooths the aim angle and ignores one-frame jumps.
 *   6. Decides whether a shot is SAFE:
 *        - must be aiming at a cell we know is up,
 *        - the up/down answer must be fresh (seen recently), not just remembered,
 *        - no tip in progress: blocks while the cell is moving or the answer is flipping,
 *          and for TIP_SETTLE_SEC after.
 *   The operator can force which cell is up if the camera gets it wrong.
 *
 * LIMELIGHT SETTINGS FOR BLUR + GLARE (web UI, pipeline 0, AprilTag):
 *   - Exposure LOW (start ~1500 us, lower if tags smear while driving), raise Gain to make
 *     up for the dark image. Short exposure is what kills motion blur.
 *   - Black level offset up a little if field lights wash out the tags.
 *   - Family 36h11, tag size 82.55 mm, ID filter 30-45, Full 3D ON.
 *   - Detector downscale 1 (or 1.5) so small/far tags still read; turn the LEDs OFF.
 *   - Re-check exposure at each event under its lights.
 */
public class HiveTracker {

    public enum Alliance { RED, BLUE }
    public enum Cell { AUDIENCE, FAR }
    public enum TipState { UNKNOWN, AUDIENCE_UP, FAR_UP }

    // ---------- Measure these on the robot ----------
    /** Limelight lens height above the tiles, inches. */
    public static double CAMERA_HEIGHT_IN = 12.0;
    /** Limelight tilt up from level, degrees. */
    public static double CAMERA_PITCH_DEG = 25.0;

    // ---------- Start of match ----------
    /** Field setup guide: at the start of each match the RED HIVE's audience-side cell is up. */
    public static TipState START_TIP_RED = TipState.AUDIENCE_UP;
    /** Fill in from the Event Field Setup Guide (left UNKNOWN until confirmed). */
    public static TipState START_TIP_BLUE = TipState.UNKNOWN;

    // ---------- Tip detection ----------
    public static double DEFAULT_UP_HEIGHT_IN = 49.7;
    public static double DEFAULT_DOWN_HEIGHT_IN = 35.5;
    /** Two visible cells must differ by at least this much to say which is up. */
    public static double MIN_HEIGHT_DIFF_IN = 4.0;
    public static int FRAMES_TO_CONFIRM = 3;
    /** Up/down answer is "fresh" for this long after it was last seen; after that, no shots. */
    public static double TIP_STALE_SEC = 3.0;
    /** A cell moving this much (height) between frames means the HIVE is tipping. */
    public static double TIP_MOTION_IN = 5.0;
    /** After any sign of tipping, block shots this long. */
    public static double TIP_SETTLE_SEC = 0.3;
    /** Use "higher in the image" to pick the up cell when 3D isn't available. */
    public static boolean ALLOW_TY_FALLBACK = true;

    // ---------- Glare / blur filtering ----------
    public static long MAX_STALENESS_MS = 250;
    /** Tags smaller than this (% of image) are ignored as noise. */
    public static double MIN_TAG_AREA = 0.003;
    /** Tag heights outside this range are impossible -> bad pose (glare/blur). */
    public static double MIN_VALID_HEIGHT_IN = 15, MAX_VALID_HEIGHT_IN = 80;
    /** A tag this far from the middle of its cell's other tags is thrown out. */
    public static double MAX_TAG_FROM_CELL_IN = 18;
    /** 0..1, higher = smoother aim but more lag. */
    public static double AIM_SMOOTHING = 0.25;
    /** One-frame aim jumps bigger than this are ignored unless they repeat. */
    public static double JUMP_REJECT_DEG = 15;

    private static final double M_TO_IN = 39.3701;
    private static final double[] ROW_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

    /** One accepted tag this frame. */
    private static class Tag {
        int index;          // 0..3 position in the row
        double tx, ty;      // degrees
        boolean has3d;
        double right, fwd;  // horizontal position from camera, inches (level frame)
        double height;      // above tiles, inches
    }

    /** What we can see of one cell this frame. */
    public static class CellView {
        public int tagCount;
        public double tx, ty;          // aim angle to cell center (deg, + = right) and avg ty
        public double heightIn = Double.NaN;
        public double rangeIn = Double.NaN; // horizontal distance to cell center
        public boolean centerFrom3d;
        /** Cell center from the camera, inches, level frame: + right, + forward (valid if centerFrom3d). */
        public double centerRightIn = Double.NaN, centerFwdIn = Double.NaN;

        double heightEma = Double.NaN;
        final ElapsedTime lastSeen = new ElapsedTime();
        double axisRight = Double.NaN, axisFwd = Double.NaN; // tag-row direction (per inch of offset)
        final ElapsedTime axisAge = new ElapsedTime();

        public boolean seen() { return tagCount > 0; }
    }

    private final Limelight3A limelight;
    private Alliance alliance;

    private final CellView audience = new CellView();
    private final CellView far = new CellView();

    private TipState tipState = TipState.UNKNOWN;
    private TipState candidate = TipState.UNKNOWN;
    private int candidateFrames = 0;
    private Cell forcedUp = null;
    private boolean tipEverConfirmed = false;
    private final ElapsedTime tipConfirmedTimer = new ElapsedTime();
    private long tipMotionAtMs = 0; // last sign of tipping (0 = never)
    private String tipMotionReason = "";

    private double upHeightCal = DEFAULT_UP_HEIGHT_IN, downHeightCal = DEFAULT_DOWN_HEIGHT_IN;
    private int upSamples = 0, downSamples = 0;

    private Cell targetCell = null, lastTargetCell = null;
    private int lastTargetTagCount = 0;
    private double aimTx = 0;
    private boolean aimValid = false;
    private int jumpFrames = 0;
    private long resultAgeMs = -1;

    // Camera frames: the loop runs faster than the camera, so the same frame comes back many
    // loops in a row. Each frame is used ONCE (re-using a stale tx is what made the turret hunt).
    private double lastFrameTs = Double.NaN;
    private boolean newFrame = false;
    private double frameAgeMs = 0;            // how old the picture is: staleness + capture + processing
    private int framesThisSec = 0, fps = 0;
    private final com.qualcomm.robotcore.util.ElapsedTime fpsTimer = new com.qualcomm.robotcore.util.ElapsedTime();

    public HiveTracker(HardwareMap hardwareMap, Alliance alliance) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();
        this.alliance = null;
        setAlliance(alliance);
    }

    public void setAlliance(Alliance newAlliance) {
        if (newAlliance == alliance) return;
        alliance = newAlliance;
        // different HIVE: start from the field-setup start state, nothing confirmed yet
        tipState = (alliance == Alliance.RED) ? START_TIP_RED : START_TIP_BLUE;
        candidate = TipState.UNKNOWN;
        candidateFrames = 0;
        tipEverConfirmed = false;
        forcedUp = null;
        targetCell = lastTargetCell = null;
        aimValid = false;
    }

    public Alliance getAlliance() { return alliance; }

    /** Operator fix if the camera has the wrong cell: force which cell is up (null = back to auto). */
    public void forceUpCell(Cell cell) {
        forcedUp = cell;
        if (cell != null) {
            tipState = (cell == Cell.AUDIENCE) ? TipState.AUDIENCE_UP : TipState.FAR_UP;
            candidate = tipState;
            candidateFrames = FRAMES_TO_CONFIRM;
        }
    }

    public Cell getForcedUpCell() { return forcedUp; }

    // =====================================================================
    public void update() {
        if (fpsTimer.seconds() >= 1.0) { fps = framesThisSec; framesThisSec = 0; fpsTimer.reset(); }
        LLResult result = limelight.getLatestResult();
        newFrame = false;
        if (result != null) {
            resultAgeMs = result.getStaleness();
            boolean sameFrame = result.getTimestamp() == lastFrameTs;
            // Same picture as last loop and still fresh: keep everything as it is.
            if (sameFrame && result.getStaleness() <= MAX_STALENESS_MS) return;
            if (!sameFrame) {
                newFrame = true;
                framesThisSec++;
                lastFrameTs = result.getTimestamp();
                frameAgeMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
            }
        } else {
            resultAgeMs = -1;
        }
        resetView(audience);
        resetView(far);

        List<Tag> audienceTags = new ArrayList<>();
        List<Tag> farTags = new ArrayList<>();

        if (result != null && result.isValid() && result.getStaleness() <= MAX_STALENESS_MS) {
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                int id = f.getFiducialId();
                Cell cell = cellForTag(id);
                if (cell == null) continue;                        // other alliance
                if (f.getTargetArea() < MIN_TAG_AREA) continue;     // too small to trust
                Tag t = makeTag(f, id - firstIdOf(cell));
                if (t.has3d && (t.height < MIN_VALID_HEIGHT_IN || t.height > MAX_VALID_HEIGHT_IN)) {
                    t.has3d = false;   // bad 3D (glare/blur): still use the tag to aim, just not its height
                }
                (cell == Cell.AUDIENCE ? audienceTags : farTags).add(t);
            }
        }

        buildView(audience, rejectOutliers(audienceTags));
        buildView(far, rejectOutliers(farTags));

        detectTipMotion();
        updateTipState();
        chooseTarget();
        updateAim();
    }

    // ------------------------- tags -> cells -------------------------

    private Cell cellForTag(int id) {
        if (alliance == Alliance.RED) {
            if (id >= 30 && id <= 33) return Cell.FAR;
            if (id >= 34 && id <= 37) return Cell.AUDIENCE;
        } else {
            if (id >= 38 && id <= 41) return Cell.AUDIENCE;
            if (id >= 42 && id <= 45) return Cell.FAR;
        }
        return null;
    }

    private int firstIdOf(Cell cell) {
        if (alliance == Alliance.RED) return cell == Cell.FAR ? 30 : 34;
        return cell == Cell.AUDIENCE ? 38 : 42;
    }

    private Tag makeTag(LLResultTypes.FiducialResult f, int index) {
        Tag t = new Tag();
        t.index = index;
        t.tx = f.getTargetXDegrees();
        t.ty = f.getTargetYDegrees();
        Pose3D pose = f.getTargetPoseCameraSpace();
        if (pose != null) {
            Position p = pose.getPosition();                 // camera space, meters: +x right, +y down, +z fwd
            if (p.x != 0 || p.y != 0 || p.z != 0) {
                double pitch = Math.toRadians(CAMERA_PITCH_DEG);
                double xIn = p.x * M_TO_IN, yIn = p.y * M_TO_IN, zIn = p.z * M_TO_IN;
                t.has3d = true;
                t.right = xIn;
                t.fwd = zIn * Math.cos(pitch) + yIn * Math.sin(pitch);
                t.height = CAMERA_HEIGHT_IN + zIn * Math.sin(pitch) - yIn * Math.cos(pitch);
            }
        }
        return t;
    }

    /** Throw out a tag sitting far away from the middle of its cell's other tags (bad pose). */
    private List<Tag> rejectOutliers(List<Tag> tags) {
        if (tags.size() < 3) return tags;
        List<Double> rs = new ArrayList<>(), fs = new ArrayList<>();
        for (Tag t : tags) if (t.has3d) { rs.add(t.right); fs.add(t.fwd); }
        if (rs.size() < 3) return tags;
        double mr = median(rs), mf = median(fs);
        List<Tag> kept = new ArrayList<>();
        for (Tag t : tags) {
            if (t.has3d && Math.hypot(t.right - mr, t.fwd - mf) > MAX_TAG_FROM_CELL_IN) t.has3d = false;
            kept.add(t);
        }
        return kept;
    }

    private void resetView(CellView v) {
        v.tagCount = 0; v.tx = 0; v.ty = 0;
        v.heightIn = Double.NaN; v.rangeIn = Double.NaN; v.centerFrom3d = false;
        v.centerRightIn = Double.NaN; v.centerFwdIn = Double.NaN;
    }

    private void buildView(CellView v, List<Tag> tags) {
        if (tags.isEmpty()) {
            if (v.lastSeen.seconds() > 0.5) v.heightEma = Double.NaN;
            return;
        }
        v.tagCount = tags.size();
        v.lastSeen.reset();

        double txSum = 0, tySum = 0, hSum = 0;
        int n3d = 0;
        Tag a = null, b = null; // widest-spaced 3D pair, to find the row direction
        for (Tag t : tags) {
            txSum += t.tx;
            tySum += t.ty;
            if (t.has3d) {
                hSum += t.height;
                n3d++;
                if (a == null || t.index < a.index) a = t;
                if (b == null || t.index > b.index) b = t;
            }
        }
        v.tx = txSum / tags.size();
        v.ty = tySum / tags.size();
        if (n3d == 0) return;
        v.heightIn = hSum / n3d;

        // Row direction from two tags with known spacing (handles any viewing angle)
        if (a != null && b != null && a != b) {
            double spacing = ROW_OFFSETS_IN[b.index] - ROW_OFFSETS_IN[a.index];
            v.axisRight = (b.right - a.right) / spacing;
            v.axisFwd = (b.fwd - a.fwd) / spacing;
            v.axisAge.reset();
        }
        boolean axisOk = !Double.isNaN(v.axisRight) && v.axisAge.seconds() < 0.5;

        // Cell center = each tag moved back along the row by its known offset, averaged
        double cr = 0, cf = 0;
        for (Tag t : tags) {
            if (!t.has3d) continue;
            cr += t.right;
            cf += t.fwd;
            if (axisOk) {
                cr -= v.axisRight * ROW_OFFSETS_IN[t.index];
                cf -= v.axisFwd * ROW_OFFSETS_IN[t.index];
            }
        }
        cr /= n3d;
        cf /= n3d;
        v.tx = Math.toDegrees(Math.atan2(cr, cf));
        v.rangeIn = Math.hypot(cr, cf);
        v.centerFrom3d = true;
        v.centerRightIn = cr;
        v.centerFwdIn = cf;
    }

    // ------------------------- tip state -------------------------

    private double upThreshold() {
        return (upHeightCal + downHeightCal) / 2.0;
    }

    /** A cell suddenly changing height, or the tags we were aiming at vanishing, = tipping. */
    private void detectTipMotion() {
        for (Cell c : Cell.values()) {
            CellView v = view(c);
            if (Double.isNaN(v.heightIn)) continue;
            if (!Double.isNaN(v.heightEma) && Math.abs(v.heightIn - v.heightEma) > TIP_MOTION_IN) {
                markTipMotion(c + " cell moving");
            }
            v.heightEma = Double.isNaN(v.heightEma) ? v.heightIn : 0.7 * v.heightEma + 0.3 * v.heightIn;
        }
        // Tags turn away from us the moment a cell starts to tip
        if (lastTargetCell != null && lastTargetTagCount >= 3 && !audience.seen() && !far.seen()) {
            markTipMotion("target tags vanished");
        }
    }

    private void markTipMotion(String reason) {
        tipMotionAtMs = System.currentTimeMillis();
        tipMotionReason = reason;
    }

    private void updateTipState() {
        TipState vote = TipState.UNKNOWN;
        boolean aH = !Double.isNaN(audience.heightIn), fH = !Double.isNaN(far.heightIn);

        if (aH && fH) {
            double diff = audience.heightIn - far.heightIn;
            if (Math.abs(diff) >= MIN_HEIGHT_DIFF_IN) vote = diff > 0 ? TipState.AUDIENCE_UP : TipState.FAR_UP;
        } else if (aH) {
            vote = audience.heightIn > upThreshold() ? TipState.AUDIENCE_UP : TipState.FAR_UP;
        } else if (fH) {
            vote = far.heightIn > upThreshold() ? TipState.FAR_UP : TipState.AUDIENCE_UP;
        } else if (ALLOW_TY_FALLBACK && audience.tagCount >= 2 && far.tagCount >= 2) {
            vote = audience.ty > far.ty ? TipState.AUDIENCE_UP : TipState.FAR_UP;
        }

        if (vote == TipState.UNKNOWN) return; // nothing new: keep last state (it goes stale on its own)

        if (forcedUp != null) {
            // operator decides; still watch for disagreement as a tip warning
            if (vote != tipState) markTipMotion("camera disagrees with forced cell");
            tipConfirmedTimer.reset();
            tipEverConfirmed = true;
            return;
        }

        if (vote == candidate) candidateFrames++;
        else { candidate = vote; candidateFrames = 1; }

        if (tipState != TipState.UNKNOWN && candidate != tipState && candidateFrames >= 2) {
            markTipMotion("up/down answer flipping");
        }

        if (candidateFrames >= FRAMES_TO_CONFIRM) {
            tipState = candidate;
            tipEverConfirmed = true;
            tipConfirmedTimer.reset();
            calibrateHeights();
        }
    }

    /** Learn this field's real up/down tag heights (fields differ by ~1 in). */
    private void calibrateHeights() {
        Cell up = getUpCell();
        if (up == null) return;
        CellView u = view(up), d = view(other(up));
        if (!Double.isNaN(u.heightIn)) { upHeightCal = blend(upHeightCal, u.heightIn, upSamples++); }
        if (!Double.isNaN(d.heightIn)) { downHeightCal = blend(downHeightCal, d.heightIn, downSamples++); }
    }

    private static double blend(double avg, double x, int n) {
        double w = Math.max(0.02, 1.0 / (n + 2)); // fast at first, then slow
        return avg + w * (x - avg);
    }

    // ------------------------- target + aim -------------------------

    private void chooseTarget() {
        Cell up = getUpCell();
        Cell pick = null;
        if (up != null && view(up).seen()) {
            pick = up;                                            // normal case
        } else if (up == null && !Double.isNaN(audience.heightIn) && !Double.isNaN(far.heightIn)) {
            pick = audience.heightIn > far.heightIn ? Cell.AUDIENCE : Cell.FAR;
        } else if (lastTargetCell != null && view(lastTargetCell).seen()) {
            pick = lastTargetCell;                                // don't hop cells on noise
        } else if (audience.seen() || far.seen()) {
            pick = audience.tagCount >= far.tagCount ? Cell.AUDIENCE : Cell.FAR;
            if (!audience.seen()) pick = Cell.FAR;
        }
        if (pick != targetCell) aimValid = false;                 // new cell: don't smooth across
        targetCell = pick;
        lastTargetCell = (pick != null) ? pick : lastTargetCell;
        lastTargetTagCount = (pick != null) ? view(pick).tagCount : 0;
    }

    private void updateAim() {
        if (targetCell == null) return;
        double raw = view(targetCell).tx;
        if (!aimValid) {
            aimTx = raw;
            aimValid = true;
            jumpFrames = 0;
            return;
        }
        if (Math.abs(raw - aimTx) > JUMP_REJECT_DEG && jumpFrames < 1) {
            jumpFrames++;                                         // one-frame glitch: ignore
            return;
        }
        jumpFrames = 0;
        aimTx = AIM_SMOOTHING * aimTx + (1 - AIM_SMOOTHING) * raw;
    }

    // ------------------------- getters -------------------------

    public CellView view(Cell cell) { return cell == Cell.AUDIENCE ? audience : far; }

    private static Cell other(Cell c) { return c == Cell.AUDIENCE ? Cell.FAR : Cell.AUDIENCE; }

    public TipState getTipState() { return tipState; }

    public Cell getUpCell() {
        if (tipState == TipState.AUDIENCE_UP) return Cell.AUDIENCE;
        if (tipState == TipState.FAR_UP) return Cell.FAR;
        return null;
    }

    public boolean hasTarget() { return targetCell != null; }
    public Cell getTargetCell() { return targetCell; }

    /** Smoothed angle to the target cell's center, deg (+ = right of camera center). */
    public double getAimTx() { return targetCell == null ? 0 : aimTx; }

    /** Horizontal distance to the target cell center, inches (NaN without 3D). */
    public double getTargetRangeIn() { return targetCell == null ? Double.NaN : view(targetCell).rangeIn; }

    /** Up/down answer was seen recently (or forced by the operator). */
    public boolean isTipConfirmed() {
        return forcedUp != null || (tipEverConfirmed && tipConfirmedTimer.seconds() < TIP_STALE_SEC);
    }

    /** A tip may be happening right now (or just did). */
    public boolean isTipUnsettled() {
        return System.currentTimeMillis() - tipMotionAtMs < TIP_SETTLE_SEC * 1000;
    }

    /** The tracker's half of "OK to shoot". The turret adds "centered and steady". */
    public boolean isShotAllowed() { return shotBlockReason() == null; }

    /** Why a shot is blocked, or null if it's allowed. */
    public String shotBlockReason() {
        if (targetCell == null) return "no tags";
        if (getUpCell() == null) return "don't know which cell is up";
        if (targetCell != getUpCell()) return "aiming at DOWN cell";
        if (!isTipConfirmed()) return "up/down not seen recently";
        if (isTipUnsettled()) return "hive tipping (" + tipMotionReason + ")";
        return null;
    }

    public boolean isConnected() { return limelight.isConnected(); }

    /** For BallFinder: it borrows the camera (switches to the ball pipeline, then back to 0). */
    public Limelight3A getLimelight() { return limelight; }

    /** True on the loop a NEW camera picture arrived (the turret only updates its aim then). */
    public boolean isNewFrame() { return newFrame; }
    /** How old the newest picture was when it arrived, ms (staleness + capture + processing). */
    public double getFrameAgeMs() { return frameAgeMs; }
    /** Camera pictures per second actually received. */
    public int getFps() { return fps; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Limelight", "%s  %d fps  picture %.0f ms old", isConnected() ? "connected" : "NOT CONNECTED",
                fps, frameAgeMs);
        telemetry.addData("Aim tx", hasTarget() ? String.format("%.1f deg (%s cell, %d tags)", aimTx, targetCell,
                view(targetCell).tagCount) : "no target");
        telemetry.addData("Tip state", "%s %s%s", tipState,
                forcedUp != null ? "(FORCED)" : isTipConfirmed() ? "(fresh)" : "(stale/unconfirmed)",
                isTipUnsettled() ? "  TIPPING" : "");
        telemetry.addData("Up/down cal", "up %.1f  down %.1f  cutoff %.1f in", upHeightCal, downHeightCal, upThreshold());
        addCell(telemetry, "Audience cell", audience);
        addCell(telemetry, "Far cell", far);
    }

    private static void addCell(Telemetry telemetry, String name, CellView v) {
        if (!v.seen()) {
            telemetry.addData(name, "not seen");
        } else {
            telemetry.addData(name, "%d tags  tx %.1f  h %s  range %s%s", v.tagCount, v.tx,
                    Double.isNaN(v.heightIn) ? "--" : String.format("%.1f", v.heightIn),
                    Double.isNaN(v.rangeIn) ? "--" : String.format("%.0f", v.rangeIn),
                    v.centerFrom3d ? "" : "  (no 3D)");
        }
    }

    private static double median(List<Double> xs) {
        List<Double> s = new ArrayList<>(xs);
        java.util.Collections.sort(s);
        int n = s.size();
        return n % 2 == 1 ? s.get(n / 2) : (s.get(n / 2 - 1) + s.get(n / 2)) / 2.0;
    }
}
