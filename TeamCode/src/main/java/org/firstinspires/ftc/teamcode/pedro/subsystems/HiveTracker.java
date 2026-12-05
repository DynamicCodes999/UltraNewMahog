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
 * Reads the Limelight and tracks our alliance's hive.
 *
 * The field (manual section 9 and the SDK 12 tag library): each hive has two cells, audience side
 * and far side. The hive tips so only one cell faces up, and we only shoot at the up cell. Each
 * cell has 4 AprilTags (36h11, 3.25 in) on its bottom facing the floor, in a row at -6.5, -2.75,
 * +2.75 and +6.5 in:
 *     red far 30-33, red audience 34-37, blue audience 38-41, blue far 42-45
 * Other teams measured up-cell tags at about 49.7 in and down-cell tags at 35.5 in above the tiles.
 *
 * Each loop it:
 *   1. keeps our alliance's tags and drops bad ones from glare or blur (tiny tags, impossible
 *      heights, tags far from the rest of their cell),
 *   2. finds each cell's center from each tag's known place in the row, so it aims at the middle
 *      of the cell even with only 1 to 3 tags in view. It remembers which way the row runs on the
 *      field (learned whenever it sees two tags), so from an angle with a single end tag in view
 *      it still aims at the middle, not at that end tag,
 *   3. works out which cell is up from the tag heights, once it gets the same answer
 *      FRAMES_TO_CONFIRM times in a row (the up and down heights calibrate on each field),
 *   4. picks the up cell to aim at, never switching on a single bad frame,
 *   5. smooths the aim angle and ignores one-frame jumps,
 *   6. decides whether a shot is safe. It has to be aiming at a cell known to be up, the up/down
 *      answer has to be recent, and no tip can be happening (it blocks while a cell moves or the
 *      answer flips, and for TIP_SETTLE_SEC after).
 * The operator can force which cell is up if the camera gets it wrong.
 *
 * Limelight settings for blur and glare (web page, pipeline 0, AprilTag):
 *   - Low exposure (start at about 1500 us, lower if tags smear while driving), with the gain
 *     raised to make up for the dark image. Short exposure is what stops motion blur.
 *   - Black level offset up a little if the field lights wash out the tags.
 *   - Family 36h11, tag size 82.55 mm, ID filter 30-45, Full 3D on.
 *   - Detector downscale 1 (or 1.5) so small, far tags still read. LEDs off.
 *   - Check the exposure again at each event, under its lights.
 */
public class HiveTracker {

    public enum Alliance { RED, BLUE }
    public enum Cell { AUDIENCE, FAR }
    public enum TipState { UNKNOWN, AUDIENCE_UP, FAR_UP }

    // ---------- Measure these on the robot ----------
    /** Limelight lens height above the tiles with the camera tilted up at the tags, inches. */
    public static double CAMERA_HEIGHT_IN = 13.75;
    /** Limelight tilt up from level, degrees. */
    public static double CAMERA_PITCH_DEG = 49.0;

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
    /** The up/down answer counts as recent for this long after it was seen. After that, no shots. */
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
    /** Tag heights outside this range are impossible, so the pose is bad (glare or blur). */
    public static double MIN_VALID_HEIGHT_IN = 15, MAX_VALID_HEIGHT_IN = 80;
    /** A tag this far from the middle of its cell's other tags is thrown out. */
    public static double MAX_TAG_FROM_CELL_IN = 18;
    /** 0 to 1. Higher is smoother aim but more lag. */
    public static double AIM_SMOOTHING = 0.25;
    /** Frames in a row the other cell must win before the aim switches to it. */
    public static int SWITCH_FRAMES = 5;
    private int switchVotes = 0;
    /** One-frame aim jumps bigger than this are ignored unless they repeat. */
    public static double JUMP_REJECT_DEG = 15;
    /** How long the row direction learned on the field stays good. It doesn't move during a match. */
    public static double AXIS_MEMORY_SEC = 1e6;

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

        double heightEma = Double.NaN;
        final ElapsedTime lastSeen = new ElapsedTime();
        double axisRight = Double.NaN, axisFwd = Double.NaN; // tag-row direction (per inch of offset)
        /** Camera degrees per inch along the tag row, learned from any two tags seen together. */
        double degPerInch = Double.NaN;
        final ElapsedTime degPerInchAge = new ElapsedTime();
        final ElapsedTime axisAge = new ElapsedTime();
        double fieldAxisX = Double.NaN, fieldAxisY = Double.NaN;   // the row direction on the field
        final ElapsedTime fieldAxisAge = new ElapsedTime();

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
    private int otherHiveTags = 0;   // the other alliance's hive tags in this frame
    private double pitchDeg = CAMERA_PITCH_DEG;   // this OpMode's camera tilt (CycleAuto tilts it lower)
    // Which way the camera points on the field (robot heading + turret angle), from the turret.
    private double cameraYawDeg = 0;
    private boolean cameraYawKnown = false;

    // The loop runs faster than the camera, so the same frame comes back many loops in a row.
    // Each frame is used once. Reusing an old tx is what made the turret hunt back and forth.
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
        // A different hive: start from the field setup state with nothing confirmed.
        tipState = (alliance == Alliance.RED) ? START_TIP_RED : START_TIP_BLUE;
        candidate = TipState.UNKNOWN;
        candidateFrames = 0;
        tipEverConfirmed = false;
        forcedUp = null;
        targetCell = lastTargetCell = null;
        aimValid = false;
    }

    public Alliance getAlliance() { return alliance; }

    /** The camera tilt for this OpMode only, degrees up from level (default CAMERA_PITCH_DEG). */
    public void setCameraPitchDeg(double deg) { pitchDeg = deg; }
    public double getCameraPitchDeg() { return pitchDeg; }

    /**
     * Which way the camera points on the field, degrees counter-clockwise (robot heading plus
     * turret angle). The turret sets this every loop. NaN means unknown.
     */
    public void setCameraYawDeg(double deg) {
        cameraYawKnown = !Double.isNaN(deg);
        if (cameraYawKnown) cameraYawDeg = deg;
    }

    /** For the operator when the camera has the wrong cell: force which cell is up (null lets the camera decide). */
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
        otherHiveTags = 0;

        List<Tag> audienceTags = new ArrayList<>();
        List<Tag> farTags = new ArrayList<>();

        if (result != null && result.isValid() && result.getStaleness() <= MAX_STALENESS_MS) {
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                int id = f.getFiducialId();
                Cell cell = cellForTag(id);
                if (cell == null) {                                // other alliance
                    if (id >= 30 && id <= 45) otherHiveTags++;
                    continue;
                }
                if (f.getTargetArea() < MIN_TAG_AREA) continue;     // too small to trust
                Tag t = makeTag(f, id - firstIdOf(cell));
                if (t.has3d && (t.height < MIN_VALID_HEIGHT_IN || t.height > MAX_VALID_HEIGHT_IN)) {
                    t.has3d = false;   // bad 3D from glare or blur: still aim with the tag, but ignore its height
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
                double pitch = Math.toRadians(pitchDeg);
                double xIn = p.x * M_TO_IN, yIn = p.y * M_TO_IN, zIn = p.z * M_TO_IN;
                t.has3d = true;
                t.right = xIn;
                t.fwd = zIn * Math.cos(pitch) + yIn * Math.sin(pitch);
                t.height = CAMERA_HEIGHT_IN + zIn * Math.sin(pitch) - yIn * Math.cos(pitch);
            }
        }
        return t;
    }

    /** Drop a tag that sits far from the middle of its cell's other tags (a bad pose). */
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

        // Steady aim point: the cell center rebuilt from every visible tag using its known place
        // in the row, so a tag dropping out or showing up doesn't move it. The scale (degrees per
        // inch) comes from the two furthest-apart tags in view and is remembered for when only
        // one tag is visible.
        Tag lo = null, hi = null;
        for (Tag t : tags) {
            if (lo == null || t.index < lo.index) lo = t;
            if (hi == null || t.index > hi.index) hi = t;
        }
        if (lo != null && hi != null && lo != hi) {
            double dpi = (hi.tx - lo.tx) / (ROW_OFFSETS_IN[hi.index] - ROW_OFFSETS_IN[lo.index]);
            v.degPerInch = Double.isNaN(v.degPerInch) || v.degPerInchAge.seconds() > 1.5 ? dpi : 0.7 * v.degPerInch + 0.3 * dpi;
            v.degPerInchAge.reset();
        }
        double center2d = v.tx;
        boolean dpiOk = !Double.isNaN(v.degPerInch) && v.degPerInchAge.seconds() < 1.5;
        if (dpiOk) {
            double c = 0;
            for (Tag t : tags) c += t.tx - v.degPerInch * ROW_OFFSETS_IN[t.index];
            center2d = c / tags.size();
        }
        v.tx = center2d;
        if (n3d == 0) return;
        v.heightIn = hSum / n3d;

        // Row direction from two tags with known spacing (handles any viewing angle)
        double yaw = Math.toRadians(cameraYawDeg);
        if (a != null && b != null && a != b) {
            double spacing = ROW_OFFSETS_IN[b.index] - ROW_OFFSETS_IN[a.index];
            v.axisRight = (b.right - a.right) / spacing;
            v.axisFwd = (b.fwd - a.fwd) / spacing;
            v.axisAge.reset();
            if (cameraYawKnown) {
                // Same direction on the field: forward points along yaw, right is 90 deg clockwise from it.
                double fx = v.axisFwd * Math.cos(yaw) + v.axisRight * Math.sin(yaw);
                double fy = v.axisFwd * Math.sin(yaw) - v.axisRight * Math.cos(yaw);
                boolean fresh = !Double.isNaN(v.fieldAxisX) && v.fieldAxisAge.seconds() < AXIS_MEMORY_SEC;
                v.fieldAxisX = fresh ? 0.8 * v.fieldAxisX + 0.2 * fx : fx;
                v.fieldAxisY = fresh ? 0.8 * v.fieldAxisY + 0.2 * fy : fy;
                v.fieldAxisAge.reset();
            }
        } else if (cameraYawKnown && !Double.isNaN(v.fieldAxisX) && v.fieldAxisAge.seconds() < AXIS_MEMORY_SEC
                && v.axisAge.seconds() >= 0.5) {
            // One tag: turn the remembered field direction back into the camera's view.
            v.axisFwd = v.fieldAxisX * Math.cos(yaw) + v.fieldAxisY * Math.sin(yaw);
            v.axisRight = v.fieldAxisX * Math.sin(yaw) - v.fieldAxisY * Math.cos(yaw);
        }
        boolean axisOk = !Double.isNaN(v.axisRight) && (v.axisAge.seconds() < 0.5
                || (cameraYawKnown && !Double.isNaN(v.fieldAxisX) && v.fieldAxisAge.seconds() < AXIS_MEMORY_SEC));

        // Fewer than two tags in 2D (or no recent scale): aim at the 3D cell center instead of
        // the tag itself. Each tag is moved along the row to the middle, and the aim is shifted
        // by how much that moves it in the picture.
        if (axisOk && (!dpiOk || lo == hi)) {
            double pitch = Math.toRadians(pitchDeg);
            double c = 0;
            int n = 0;
            for (Tag t : tags) {
                if (!t.has3d) continue;
                double off = ROW_OFFSETS_IN[t.index];
                double up = t.height - CAMERA_HEIGHT_IN;
                double zTag = t.fwd * Math.cos(pitch) + up * Math.sin(pitch);
                double cRight = t.right - v.axisRight * off;
                double zMid = (t.fwd - v.axisFwd * off) * Math.cos(pitch) + up * Math.sin(pitch);
                c += t.tx + Math.toDegrees(Math.atan2(cRight, zMid) - Math.atan2(t.right, zTag));
                n++;
            }
            if (n > 0) v.tx = c / n;
        }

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
        // The 3D center is only used for distance; the aim stays on the 2D center above, so it
        // doesn't jump when a tag's 3D comes and goes.
        v.rangeIn = Math.hypot(cr, cf);
        v.centerFrom3d = true;
    }

    // ------------------------- tip state -------------------------

    private double upThreshold() {
        return (upHeightCal + downHeightCal) / 2.0;
    }

    /** A cell suddenly changing height, or the target tags vanishing, means it's tipping. */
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

        if (vote == TipState.UNKNOWN) return; // nothing new, keep the last answer (it goes stale on its own)

        if (forcedUp != null) {
            // The operator decides, but a disagreement still counts as a tip warning.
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
        // Stick with the current cell while it's still in view, unless the other one wins
        // SWITCH_FRAMES frames in a row. Otherwise noise flips the target and the turret jerks.
        if (pick != null && targetCell != null && pick != targetCell && view(targetCell).seen()) {
            switchVotes++;
            if (switchVotes < SWITCH_FRAMES) pick = targetCell;
            else switchVotes = 0;
        } else {
            switchVotes = 0;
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

    /** This frame's angle to the target cell before smoothing, deg (NaN with no target). */
    public double getRawTx() { return targetCell == null ? Double.NaN : view(targetCell).tx; }

    /** Tags seen on the target cell this frame. */
    public int getTargetTagCount() { return targetCell == null ? 0 : view(targetCell).tagCount; }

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
        if (targetCell != getUpCell()) return "aiming at the down cell";
        if (!isTipConfirmed()) return "up/down not seen recently";
        if (isTipUnsettled()) return "hive is tipping (" + tipMotionReason + ")";
        return null;
    }

    public boolean isConnected() { return limelight.isConnected(); }

    /** The camera sees the other alliance's hive this frame (so the alliance setting may be wrong). */
    public boolean seesOtherHive() { return otherHiveTags > 0; }

    /** BallFinder borrows the camera, switching to the ball pipeline and back to 0. */
    public Limelight3A getLimelight() { return limelight; }

    /** True on the loop a new camera frame arrived. The turret only updates its aim then. */
    public boolean isNewFrame() { return newFrame; }
    /** How old the newest frame was when it arrived, in ms (capture plus processing plus waiting). */
    public double getFrameAgeMs() { return frameAgeMs; }
    /** Camera frames received per second. */
    public int getFps() { return fps; }

    /** Tags seen on each of our cells this frame, by tag number, for checking the camera. */
    public String cellsSummary() {
        int a0 = firstIdOf(Cell.AUDIENCE), f0 = firstIdOf(Cell.FAR);
        return String.format(java.util.Locale.US, "%d-%d: %s. %d-%d: %s. Other hive: %d",
                a0, a0 + 3, cellWord(Cell.AUDIENCE), f0, f0 + 3, cellWord(Cell.FAR), otherHiveTags);
    }

    private String cellWord(Cell c) {
        CellView v = view(c);
        String s = v.seen() ? v.tagCount + " tags" : "none";
        if (c == getUpCell()) s += ", up";
        if (c == targetCell) s += ", aiming";
        return s;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Limelight", isConnected()
                ? String.format(java.util.Locale.US, "%d fps, frames %.0f ms old", fps, frameAgeMs) : "NOT PLUGGED IN");
        telemetry.addData("Aim", hasTarget() ? String.format(java.util.Locale.US, "%.1f deg off, %s cell, %d tags", aimTx, targetCell,
                view(targetCell).tagCount) : "no target");
        telemetry.addData("Up cell", "%s, %s%s", tipState,
                forcedUp != null ? "forced by the operator" : isTipConfirmed() ? "seen just now" : "not seen recently",
                isTipUnsettled() ? ", TIPPING" : "");
        telemetry.addData("Cell heights", "up %.1f, down %.1f, cutoff %.1f in", upHeightCal, downHeightCal, upThreshold());
        addCell(telemetry, "Audience cell", audience);
        addCell(telemetry, "Far cell", far);
    }

    private static void addCell(Telemetry telemetry, String name, CellView v) {
        if (!v.seen()) {
            telemetry.addData(name, "not seen");
        } else {
            telemetry.addData(name, "%d tags, %.1f deg, %s in up, %s in away%s", v.tagCount, v.tx,
                    Double.isNaN(v.heightIn) ? "?" : String.format(java.util.Locale.US, "%.1f", v.heightIn),
                    Double.isNaN(v.rangeIn) ? "?" : String.format(java.util.Locale.US, "%.0f", v.rangeIn),
                    v.centerFrom3d ? "" : " (no 3D)");
        }
    }

    private static double median(List<Double> xs) {
        List<Double> s = new ArrayList<>(xs);
        java.util.Collections.sort(s);
        int n = s.size();
        return n % 2 == 1 ? s.get(n / 2) : (s.get(n / 2 - 1) + s.get(n / 2)) / 2.0;
    }
}
