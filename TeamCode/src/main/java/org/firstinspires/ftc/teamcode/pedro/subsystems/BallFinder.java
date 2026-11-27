package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

/**
 * Finds loose balls (pollen) on the floor with the Limelight's COLOR pipeline, and turns
 * "where is the blob in the picture" into "where is the ball on the field".
 *
 * The Limelight can only do one job at a time, so it takes turns:
 *   lookAtHive()  -> pipeline 0 (AprilTags), tilt up   : aiming + tip watching
 *   lookAtFloor() -> BALL_PIPELINE (color), tilt down  : ball hunting
 * The auto never shoots without a fresh look at the hive, so looking away is safe.
 *
 * NEEDS: a color pipeline made in the Limelight web page (pick the pollen color) saved as
 * BALL_PIPELINE, and a way to see the floor. Two ways the camera can be mounted:
 *   - TEAM ROBOT: camera rides the turret, a tilt servo "cameraTilt" points it down for balls.
 *     Without the servo it points up at the hive and can't see the floor (ball hunting skipped).
 *   - FIXED_FLOOR_CAMERA = true (home robot): camera bolted to the robot body, always looking
 *     down at the floor. Uses the FIXED_* numbers below and ignores the turret angle.
 */
public class BallFinder {
    public static int HIVE_PIPELINE = 0;
    public static int BALL_PIPELINE = 1;

    // Tilt servo (positional). MEASURE: servo positions and the camera pitch they give.
    public static double TILT_UP_POS = 0.5, TILT_DOWN_POS = 0.2;
    public static double PITCH_UP_DEG = 25;      // same as HiveTracker.CAMERA_PITCH_DEG
    public static double PITCH_DOWN_DEG = -30;   // negative = looking down
    public static double TILT_MOVE_SEC = 0.2;    // servo travel + a frame

    public static double CAMERA_HEIGHT_IN = 12;
    /** Camera position on the robot: forward / left of robot center (it rides the turret). */
    public static double CAMERA_FORWARD_IN = 0, CAMERA_LEFT_IN = 5.5;
    public static double BALL_RADIUS_IN = 2.5;
    /** Limelight 3A vertical half field of view. */
    public static double HALF_VFOV_DEG = 21;
    // ---- Fixed floor camera (bolted to the body, looking down). MEASURE these on the robot. ----
    public static boolean FIXED_FLOOR_CAMERA = false;
    public static double FIXED_PITCH_DEG = -30;     // negative = looking down (level = 0)
    public static double FIXED_HEIGHT_IN = 8;       // floor to the camera lens
    public static double FIXED_FORWARD_IN = 6;      // lens forward of robot center
    public static double FIXED_LEFT_IN = 0;         // lens left of robot center
    public static double FIXED_YAW_DEG = 0;         // + = camera turned left of straight ahead

    public static double MIN_BLOB_AREA = 0.05;   // % of image, ignore specks
    public static double MAX_BALL_DISTANCE_IN = 72;

    private final Limelight3A limelight;
    private final Servo tilt;
    private boolean floorMode = false;
    private final ElapsedTime sinceSwitch = new ElapsedTime();

    private Pose lastBall = null;
    private double lastDistance = Double.NaN, lastBearingDeg = Double.NaN;
    private int blobsSeen = 0, rawBlobs = 0, lastPipeline = -1;
    private double lastTx = Double.NaN, lastTy = Double.NaN, lastArea = Double.NaN;
    private String why = null;

    public BallFinder(HardwareMap hardwareMap, Limelight3A limelight) {
        this.limelight = limelight;
        Servo t;
        try { t = hardwareMap.get(Servo.class, "cameraTilt"); } catch (Exception e) { t = null; }
        tilt = t;
        if (tilt != null) tilt.setPosition(TILT_UP_POS);
    }

    public boolean hasTilt() { return tilt != null; }
    public boolean isFixed() { return FIXED_FLOOR_CAMERA; }

    /** Camera pitch while ball hunting. */
    private double floorPitch() {
        if (FIXED_FLOOR_CAMERA) return FIXED_PITCH_DEG;
        return hasTilt() ? PITCH_DOWN_DEG : PITCH_UP_DEG;
    }

    /** The lowest ray the camera can see must point below the horizon to see the floor. */
    public boolean canSeeFloor() {
        return floorPitch() - HALF_VFOV_DEG < -5;
    }

    public void lookAtFloor() {
        if (floorMode) return;
        floorMode = true;
        limelight.pipelineSwitch(BALL_PIPELINE);
        if (tilt != null && !FIXED_FLOOR_CAMERA) tilt.setPosition(TILT_DOWN_POS);
        sinceSwitch.reset();
        lastBall = null;
    }

    public void lookAtHive() {
        if (!floorMode) return;
        floorMode = false;
        limelight.pipelineSwitch(HIVE_PIPELINE);
        if (tilt != null && !FIXED_FLOOR_CAMERA) tilt.setPosition(TILT_UP_POS);
        sinceSwitch.reset();
    }

    public boolean isLookingAtFloor() { return floorMode; }

    /** Camera has settled on the new job (servo moved, pipeline switched). */
    public boolean isSettled() { return sinceSwitch.seconds() > TILT_MOVE_SEC; }

    /**
     * Call each loop in floor mode. robot = current field pose, turretDeg = turret angle
     * (0 = forward, + = left). Returns the nearest ball on the field, or null.
     */
    public Pose update(Pose robot, double turretDeg) {
        lastBall = null;
        blobsSeen = 0;
        rawBlobs = 0;
        why = null;
        if (!floorMode) { why = "not in floor mode"; return null; }
        if (!isSettled()) { why = "switching pipeline"; return null; }
        LLResult r = limelight.getLatestResult();
        if (r == null) { why = "no result from the camera (not started / unplugged?)"; return null; }
        lastPipeline = r.getPipelineIndex();
        if (lastPipeline != BALL_PIPELINE) {
            why = "camera is on pipeline " + lastPipeline + ", want " + BALL_PIPELINE;
            limelight.pipelineSwitch(BALL_PIPELINE);   // keep asking (a switch can get lost)
            return null;
        }
        List<LLResultTypes.ColorResult> blobs = r.getColorResults();
        if (blobs == null || blobs.isEmpty()) {
            why = r.isValid() ? "pipeline found nothing (is it a COLOR pipeline?)" : "no blob (check the color range)";
            return null;
        }
        rawBlobs = blobs.size();

        double pitch = floorPitch();
        double camHeight = FIXED_FLOOR_CAMERA ? FIXED_HEIGHT_IN : CAMERA_HEIGHT_IN;
        double camFwd = FIXED_FLOOR_CAMERA ? FIXED_FORWARD_IN : CAMERA_FORWARD_IN;
        double camLeft = FIXED_FLOOR_CAMERA ? FIXED_LEFT_IN : CAMERA_LEFT_IN;
        // which way the camera faces relative to the robot (fixed = body, else = turret)
        double camYawDeg = FIXED_FLOOR_CAMERA ? FIXED_YAW_DEG : turretDeg;

        double best = Double.MAX_VALUE;
        for (LLResultTypes.ColorResult b : blobs) {
            lastTx = b.getTargetXDegrees();
            lastTy = b.getTargetYDegrees();
            lastArea = b.getTargetArea();
            if (b.getTargetArea() < MIN_BLOB_AREA) { why = String.format("blob too small (%.2f%% < %.2f%%)", lastArea, MIN_BLOB_AREA); continue; }
            blobsSeen++;
            double down = -(pitch + b.getTargetYDegrees());       // degrees below horizontal
            if (down < 2) { why = String.format("blob is at/above the horizon (pitch %.0f + ty %.1f)", pitch, lastTy); continue; }
            double dist = (camHeight - BALL_RADIUS_IN) / Math.tan(Math.toRadians(down));
            if (dist > MAX_BALL_DISTANCE_IN) { why = String.format("blob too far (%.0f in)", dist); continue; }
            if (dist >= best) continue;
            best = dist;
            double bearing = camYawDeg - b.getTargetXDegrees();   // tx + = right, angles + = left
            lastDistance = dist;
            lastBearingDeg = bearing;
            // camera position on the field
            double h = robot.heading();
            double camX = robot.x() + camFwd * Math.cos(h) - camLeft * Math.sin(h);
            double camY = robot.y() + camFwd * Math.sin(h) + camLeft * Math.cos(h);
            double dir = h + Math.toRadians(bearing);
            lastBall = new Pose(camX + dist * Math.cos(dir), camY + dist * Math.sin(dir), dir);
        }
        if (lastBall != null) why = null;
        return lastBall;
    }

    public Pose lastBall() { return lastBall; }
    public int blobsSeen() { return blobsSeen; }
    public int rawBlobs() { return rawBlobs; }
    public int lastPipeline() { return lastPipeline; }
    /** Why there's no ball this loop (null when a ball was found). */
    public String whyNoBall() { return why; }
    /** Last blob's raw numbers from the camera, for checking the math. */
    public String rawBlob() {
        if (Double.isNaN(lastTx)) return "none yet";
        return String.format("tx %.1f deg, ty %.1f deg, area %.2f%%", lastTx, lastTy, lastArea);
    }

    public String describe() {
        if (!canSeeFloor()) return FIXED_FLOOR_CAMERA
                ? "FIXED_PITCH_DEG " + FIXED_PITCH_DEG + " doesn't point at the floor (make it more negative)"
                : "camera can't see the floor (no tilt servo 'cameraTilt'; set FIXED_FLOOR_CAMERA if it's bolted looking down)";
        if (!floorMode) return "watching the hive";
        if (lastBall == null) return "looking at the floor: " + blobsSeen + " blobs, no ball - " + why;
        return String.format("ball %.0f in away, %.0f deg -> field (%.0f, %.0f)",
                lastDistance, lastBearingDeg, lastBall.x(), lastBall.y());
    }
}
