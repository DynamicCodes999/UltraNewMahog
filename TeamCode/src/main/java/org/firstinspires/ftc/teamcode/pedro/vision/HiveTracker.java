package org.firstinspires.ftc.teamcode.pedro.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * Reads the Limelight and tracks OUR alliance's HIVE (BIOBUZZ).
 *
 * Field facts (Competition Manual section 9 + FTC SDK 12 tag library):
 *   - The HIVE structure is in the middle of the field. Each alliance has one HIVE with two
 *     CELLS: one on the audience side and one on the far (scoring) side.
 *   - The HIVE tips: only one CELL faces up at a time. We must only shoot at the UP cell.
 *   - Each CELL has 4 AprilTags (36h11, 3.25 in) on its BOTTOM, facing down at the floor.
 *       RED  far cell 30-33, RED  audience cell 34-37
 *       BLUE audience cell 38-41, BLUE far cell 42-45
 *   - Up cell tags sit ~49.7 in above the tiles, down cell tags ~35.5 in (measured by other teams).
 *
 * Only tags for the selected alliance are used; the other alliance's tags are ignored.
 *
 * Tip state (which cell is up) is decided by, in order:
 *   1. Tag height from the Limelight's 3D tag pose (needs camera height + pitch below).
 *   2. If both cells are visible but 3D isn't available: the cell higher in the image (bigger ty).
 * A new tip state must be seen FRAMES_TO_CONFIRM frames in a row before it is accepted, and
 * when no tags are visible the last known state is kept.
 */
public class HiveTracker {

    public enum Alliance { RED, BLUE }
    public enum Cell { AUDIENCE, FAR }
    public enum TipState { UNKNOWN, AUDIENCE_UP, FAR_UP }

    // ---- Measure these on the robot ----
    /** Height of the Limelight lens above the tiles, inches. */
    public static double CAMERA_HEIGHT_IN = 12.0;
    /** How far the Limelight is tilted up from level, degrees. */
    public static double CAMERA_PITCH_DEG = 25.0;

    // ---- Tip detection tuning ----
    /** Tag height above which a cell counts as UP (halfway between ~35.5 and ~49.7 in). */
    public static double UP_HEIGHT_IN = 42.6;
    /** Frames in a row that must agree before the tip state changes. */
    public static int FRAMES_TO_CONFIRM = 3;
    /** Ignore Limelight results older than this, ms. */
    public static long MAX_STALENESS_MS = 150;

    private static final double METERS_TO_IN = 39.3701;

    /** What we can see of one cell this frame. */
    public static class CellView {
        public int tagCount;
        public double tx;        // average horizontal angle to the cell's tags, deg (+ = right)
        public double ty;        // average vertical angle, deg (+ = up)
        public double heightIn;  // average tag height above tiles, NaN if no 3D data

        private double txSum, tySum, heightSum;
        private int heightCount;

        void reset() {
            tagCount = 0; tx = 0; ty = 0; heightIn = Double.NaN;
            txSum = 0; tySum = 0; heightSum = 0; heightCount = 0;
        }

        void add(double tagTx, double tagTy, double tagHeightIn) {
            tagCount++;
            txSum += tagTx;
            tySum += tagTy;
            tx = txSum / tagCount;
            ty = tySum / tagCount;
            if (!Double.isNaN(tagHeightIn)) {
                heightCount++;
                heightSum += tagHeightIn;
                heightIn = heightSum / heightCount;
            }
        }

        public boolean seen() { return tagCount > 0; }
    }

    private final Limelight3A limelight;
    private Alliance alliance;

    private final CellView audience = new CellView();
    private final CellView far = new CellView();

    private TipState tipState = TipState.UNKNOWN;
    private TipState candidate = TipState.UNKNOWN;
    private int candidateFrames = 0;

    private Cell targetCell = null;  // cell we are aiming at this frame (null = none visible)
    private long resultAgeMs = -1;

    public HiveTracker(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0); // pipeline 0 = AprilTag pipeline (set up in Limelight web UI)
        limelight.start();
    }

    public void setAlliance(Alliance alliance) {
        if (alliance != this.alliance) {
            this.alliance = alliance;
            tipState = TipState.UNKNOWN; // different HIVE, start over
            candidate = TipState.UNKNOWN;
            candidateFrames = 0;
        }
    }

    public Alliance getAlliance() { return alliance; }

    /** Call once per loop. */
    public void update() {
        audience.reset();
        far.reset();
        targetCell = null;
        resultAgeMs = -1;

        LLResult result = limelight.getLatestResult();
        if (result != null) {
            resultAgeMs = result.getStaleness();
        }
        if (result != null && result.isValid() && result.getStaleness() <= MAX_STALENESS_MS) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                Cell cell = cellForTag(tag.getFiducialId());
                if (cell == null) continue; // not our alliance's tag
                CellView view = (cell == Cell.AUDIENCE) ? audience : far;
                view.add(tag.getTargetXDegrees(), tag.getTargetYDegrees(), tagHeightIn(tag));
            }
        }

        updateTipState();
        targetCell = pickTargetCell();
    }

    /** Which of OUR cells a tag ID belongs to, or null if it's not ours. */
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

    /**
     * Tag height above the tiles from the Limelight 3D pose (camera space: +x right,
     * +y down, +z forward, meters). Returns NaN if no 3D pose was sent.
     */
    private double tagHeightIn(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null) return Double.NaN;
        Position p = pose.getPosition();
        if (p.x == 0 && p.y == 0 && p.z == 0) return Double.NaN; // 3D not enabled
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double upMeters = p.z * Math.sin(pitch) - p.y * Math.cos(pitch);
        return CAMERA_HEIGHT_IN + upMeters * METERS_TO_IN;
    }

    private void updateTipState() {
        TipState vote = TipState.UNKNOWN;

        if (audience.seen() && far.seen()) {
            boolean audienceHigher;
            if (!Double.isNaN(audience.heightIn) && !Double.isNaN(far.heightIn)) {
                audienceHigher = audience.heightIn > far.heightIn;
            } else {
                audienceHigher = audience.ty > far.ty;
            }
            vote = audienceHigher ? TipState.AUDIENCE_UP : TipState.FAR_UP;
        } else if (audience.seen() && !Double.isNaN(audience.heightIn)) {
            vote = audience.heightIn > UP_HEIGHT_IN ? TipState.AUDIENCE_UP : TipState.FAR_UP;
        } else if (far.seen() && !Double.isNaN(far.heightIn)) {
            vote = far.heightIn > UP_HEIGHT_IN ? TipState.FAR_UP : TipState.AUDIENCE_UP;
        }

        if (vote == TipState.UNKNOWN) return; // nothing to go on: keep last known state

        if (vote == candidate) {
            candidateFrames++;
        } else {
            candidate = vote;
            candidateFrames = 1;
        }
        if (candidateFrames >= FRAMES_TO_CONFIRM) {
            tipState = candidate;
        }
    }

    /** Aim at the UP cell when we can see it; otherwise any of our visible cells. */
    private Cell pickTargetCell() {
        Cell up = getUpCell();
        if (up != null && view(up).seen()) return up;
        if (audience.seen() && far.seen()) {
            return audience.ty > far.ty ? Cell.AUDIENCE : Cell.FAR; // higher one is likely up
        }
        if (audience.seen()) return Cell.AUDIENCE;
        if (far.seen()) return Cell.FAR;
        return null;
    }

    // ---------------- Getters ----------------

    public CellView view(Cell cell) { return cell == Cell.AUDIENCE ? audience : far; }

    public TipState getTipState() { return tipState; }

    /** The cell that is currently facing up, or null if unknown. */
    public Cell getUpCell() {
        if (tipState == TipState.AUDIENCE_UP) return Cell.AUDIENCE;
        if (tipState == TipState.FAR_UP) return Cell.FAR;
        return null;
    }

    /** True if any of our alliance's tags are visible this frame. */
    public boolean hasTarget() { return targetCell != null; }

    public Cell getTargetCell() { return targetCell; }

    /** Horizontal angle to the cell we're aiming at, deg (+ = target is right of center). */
    public double getTargetTx() { return targetCell == null ? 0 : view(targetCell).tx; }

    public double getTargetTy() { return targetCell == null ? 0 : view(targetCell).ty; }

    /** True only when we're aiming at a cell we KNOW is facing up. Never shoot otherwise. */
    public boolean isAimingAtUpCell() {
        return targetCell != null && targetCell == getUpCell();
    }

    public boolean isConnected() { return limelight.isConnected(); }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Limelight", isConnected() ? "connected" : "NOT CONNECTED");
        telemetry.addData("Result age (ms)", resultAgeMs);
        telemetry.addData("Tip state", tipState);
        addCell(telemetry, "Audience cell", audience);
        addCell(telemetry, "Far cell", far);
    }

    private static void addCell(Telemetry telemetry, String name, CellView v) {
        if (!v.seen()) {
            telemetry.addData(name, "not seen");
        } else {
            telemetry.addData(name, "%d tags  tx %.1f  ty %.1f  h %s",
                    v.tagCount, v.tx, v.ty,
                    Double.isNaN(v.heightIn) ? "--" : String.format("%.1f in", v.heightIn));
        }
    }
}
