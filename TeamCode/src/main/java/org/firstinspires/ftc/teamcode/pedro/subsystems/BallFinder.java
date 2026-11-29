package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

/**
 * Finds loose pollen on the floor with the Limelight's color pipeline, and works out where each
 * ball is on the field from where its blob is in the picture.
 *
 * The Limelight does one job at a time, so it takes turns:
 *   lookAtHive():  pipeline 0 (AprilTags), tilted up, for aiming and watching for tips
 *   lookAtFloor(): BALL_PIPELINE (color), tilted down, for finding balls
 * The auto always looks at the hive again before shooting, so looking away is safe.
 *
 * It needs a color pipeline tuned to the pollen in the Limelight web page, saved in slot
 * BALL_PIPELINE. The camera can be mounted two ways:
 *   - Team robot: the camera rides the turret and a tilt servo "cameraTilt" points it down.
 *     Without the servo it can't see the floor, and ball hunting is skipped.
 *   - FIXED_FLOOR_CAMERA = true (home robot): bolted to the body, always looking at the floor.
 *     It uses the FIXED_* numbers and ignores the turret.
 */
public class BallFinder {
    public static int HIVE_PIPELINE = 0;
    public static int BALL_PIPELINE = 1;

    // Tilt servo ("cameraTilt") positions, found with the CameraTiltTune TeleOp. Until both are
    // filled in, the servo is left alone and the camera counts as fixed looking at the tags, so a
    // guess can't drive the camera into the frame. The up position must give HiveTracker.CAMERA_PITCH_DEG.
    public static double TILT_UP_POS = 0.450, TILT_DOWN_POS = 0.330;
    // 0.260 measured about 74 deg down, which only sees the floor under the robot. 0.330 should
    // be about 30 deg down (worked out between 0.450 = 45 up and 0.260 = 74 down). Check it.
    public static double PITCH_DOWN_DEG = -30;   // at TILT_DOWN_POS, negative = looking down. Measure with a phone level
    public static double TILT_MOVE_SEC = 0.2;    // servo travel plus one frame

    // ---- Camera on the turret (team robot). Height and tilt are in HiveTracker, and how far the
    // lens is left of the shooter is Turret.CAMERA_LEFT_OF_SHOOTER_IN. ----
    /** Turret spin center, forward and left of the robot center, inches. */
    public static double TURRET_FORWARD_IN = -1.25, TURRET_LEFT_IN = 0;   // turret center is 8.75 in from the front, robot center 7.5
    /**
     * Lens height with the camera tilted down at TILT_DOWN_POS, inches. The lens sits about 2 in
     * out from the tilt pivot (13.75 in high tilted 49 up, 12.25 level), so about 11.25 at 30 down.
     * Measure it at the down position.
     */
    public static double CAMERA_HEIGHT_DOWN_IN = 11.25;
    /** Lens forward of the turret spin center with the turret facing straight ahead, inches. */
    public static double CAMERA_FORWARD_ON_TURRET_IN = 1.75;
    public static double BALL_RADIUS_IN = 2.5;
    /** Limelight 3A half field of view. The lens sees about 54 deg across and 42 deg up and down. */
    public static double HALF_VFOV_DEG = 21, HALF_HFOV_DEG = 27;
    // ---- Fixed floor camera, bolted to the body looking down. Measure these on the robot. ----
    public static boolean FIXED_FLOOR_CAMERA = false;
    public static double FIXED_PITCH_DEG = -30;     // negative is looking down, 0 is level
    public static double FIXED_HEIGHT_IN = 8;       // floor to the camera lens
    public static double FIXED_FORWARD_IN = 6;      // lens forward of robot center
    public static double FIXED_LEFT_IN = 0;         // lens left of robot center
    public static double FIXED_YAW_DEG = 0;         // positive is turned left of straight ahead

    public static double MIN_BLOB_AREA = 0.05;   // percent of the image, smaller is a speck
    public static double MAX_BALL_DISTANCE_IN = 72;

    private final Limelight3A limelight;
    private final Servo tilt;
    private boolean floorMode = false;
    private final ElapsedTime sinceSwitch = new ElapsedTime();

    private Pose lastBall = null;
    private final List<Pose> allBalls = new ArrayList<>();
    private double lastDistance = Double.NaN, lastBearingDeg = Double.NaN;
    private int blobsSeen = 0, rawBlobs = 0, lastPipeline = -1;
    private double lastTx = Double.NaN, lastTy = Double.NaN, lastArea = Double.NaN;
    private String why = null;

    public BallFinder(HardwareMap hardwareMap, Limelight3A limelight) {
        this.limelight = limelight;
        Servo t;
        try { t = hardwareMap.get(Servo.class, "cameraTilt"); } catch (Exception e) { t = null; }
        tiltFound = t != null;
        tilt = tiltPositionsSet() ? t : null;   // not used until CameraTiltTune numbers are in
        if (tilt != null && !FIXED_FLOOR_CAMERA) tilt.setPosition(hiveTiltPos());   // start looking at the tags
    }

    private final boolean tiltFound;

    private static boolean tiltPositionsSet() { return !Double.isNaN(TILT_UP_POS) && !Double.isNaN(TILT_DOWN_POS); }

    /** For telemetry: whether the tilt servo is in use and why not. */
    public String tiltStatus() {
        if (FIXED_FLOOR_CAMERA) return "fixed floor camera, no tilt";
        if (!tiltFound) return "no \"cameraTilt\" servo in the config";
        if (tilt == null) return "servo found, but TILT_UP_POS and TILT_DOWN_POS aren't set (run CameraTiltTune)";
        return String.format(java.util.Locale.US, "up %.3f, down %.3f", TILT_UP_POS, TILT_DOWN_POS);
    }

    public boolean hasTilt() { return tilt != null; }

    private double hiveDownDeg = 0;

    /**
     * Tilt the camera this many degrees lower than TILT_UP_POS when looking at the hive (one
     * OpMode only, it isn't saved). Tell HiveTracker too: setCameraPitchDeg(CAMERA_PITCH_DEG - deg).
     */
    public void setHiveTiltDownDeg(double deg) {
        hiveDownDeg = deg;
        if (tilt != null && !FIXED_FLOOR_CAMERA && !floorMode) tilt.setPosition(hiveTiltPos());
    }

    /** Servo position for looking at the hive, with the offset. Degrees per position from the two tuned ends. */
    private double hiveTiltPos() {
        double degPerPos = (HiveTracker.CAMERA_PITCH_DEG - PITCH_DOWN_DEG) / (TILT_UP_POS - TILT_DOWN_POS);
        return TILT_UP_POS - hiveDownDeg / degPerPos;
    }
    public boolean isFixed() { return FIXED_FLOOR_CAMERA; }

    /** Camera pitch while ball hunting. */
    private double floorPitch() {
        if (FIXED_FLOOR_CAMERA) return FIXED_PITCH_DEG;
        return hasTilt() ? PITCH_DOWN_DEG : HiveTracker.CAMERA_PITCH_DEG;   // no tilt: stuck looking at the tags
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
        if (tilt != null && !FIXED_FLOOR_CAMERA) tilt.setPosition(hiveTiltPos());
        sinceSwitch.reset();
    }

    public boolean isLookingAtFloor() { return floorMode; }

    /** True once the servo has moved and the pipeline has switched. */
    public boolean isSettled() { return sinceSwitch.seconds() > TILT_MOVE_SEC; }

    /**
     * Call each loop in floor mode with the robot's field pose and the turret angle (0 is forward,
     * positive is left). Returns the nearest ball on the field, or null. Every ball seen this
     * frame is in balls().
     */
    public Pose update(Pose robot, double turretDeg) {
        lastBall = null;
        allBalls.clear();
        blobsSeen = 0;
        rawBlobs = 0;
        why = null;
        if (!floorMode) { why = "not in floor mode"; return null; }
        if (!isSettled()) { why = "switching pipeline"; return null; }
        LLResult r = limelight.getLatestResult();
        if (r == null) { why = "nothing from the camera (unplugged or not started?)"; return null; }
        lastPipeline = r.getPipelineIndex();
        if (lastPipeline != BALL_PIPELINE) {
            why = "camera is on pipeline " + lastPipeline + ", want " + BALL_PIPELINE;
            limelight.pipelineSwitch(BALL_PIPELINE);   // ask again, a switch can get lost
            return null;
        }
        List<LLResultTypes.ColorResult> blobs = r.getColorResults();
        if (blobs == null || blobs.isEmpty()) {
            why = r.isValid() ? "pipeline found nothing (is it a color pipeline?)" : "no blob (check the color range)";
            return null;
        }
        rawBlobs = blobs.size();

        double pitch = floorPitch();
        double camHeight = FIXED_FLOOR_CAMERA ? FIXED_HEIGHT_IN
                : hasTilt() ? CAMERA_HEIGHT_DOWN_IN : HiveTracker.CAMERA_HEIGHT_IN;
        double camFwd, camLeft;
        if (FIXED_FLOOR_CAMERA) {
            camFwd = FIXED_FORWARD_IN;
            camLeft = FIXED_LEFT_IN;
        } else {
            // The lens turns with the turret around the turret's spin center.
            double t = Math.toRadians(turretDeg);
            double f = CAMERA_FORWARD_ON_TURRET_IN, l = Turret.CAMERA_LEFT_OF_SHOOTER_IN;
            camFwd = TURRET_FORWARD_IN + f * Math.cos(t) - l * Math.sin(t);
            camLeft = TURRET_LEFT_IN + f * Math.sin(t) + l * Math.cos(t);
        }
        // Which way the camera faces on the robot: the body for a fixed camera, else the turret.
        double camYawDeg = FIXED_FLOOR_CAMERA ? FIXED_YAW_DEG : turretDeg;

        double best = Double.MAX_VALUE;
        for (LLResultTypes.ColorResult b : blobs) {
            lastTx = b.getTargetXDegrees();
            lastTy = b.getTargetYDegrees();
            lastArea = b.getTargetArea();
            if (b.getTargetArea() < MIN_BLOB_AREA) { why = String.format("blob too small (%.2f%%, need %.2f%%)", lastArea, MIN_BLOB_AREA); continue; }
            blobsSeen++;
            double down = -(pitch + b.getTargetYDegrees());       // degrees below horizontal
            if (down < 2) { why = String.format("blob is at or above the horizon (pitch %.0f, ty %.1f)", pitch, lastTy); continue; }
            double dist = (camHeight - BALL_RADIUS_IN) / Math.tan(Math.toRadians(down));
            if (dist > MAX_BALL_DISTANCE_IN) { why = String.format("blob too far (%.0f in)", dist); continue; }
            double bearing = camYawDeg - b.getTargetXDegrees();   // tx is positive to the right, angles to the left
            // Camera position on the field
            double h = robot.heading();
            double camX = robot.x() + camFwd * Math.cos(h) - camLeft * Math.sin(h);
            double camY = robot.y() + camFwd * Math.sin(h) + camLeft * Math.cos(h);
            double dir = h + Math.toRadians(bearing);
            Pose ball = new Pose(camX + dist * Math.cos(dir), camY + dist * Math.sin(dir), dir);
            allBalls.add(ball);
            if (dist < best) {
                best = dist;
                lastDistance = dist;
                lastBearingDeg = bearing;
                lastBall = ball;
            }
        }
        if (lastBall != null) why = null;
        return lastBall;
    }

    public Pose lastBall() { return lastBall; }
    /** Every ball seen in the last update, in field coordinates. */
    public List<Pose> balls() { return allBalls; }

    /** The ball closest to 'from' that isn't within 'radius' of any spot in 'skip', or null. */
    public Pose nearestSkipping(Pose from, List<Pose> skip, double radius) {
        Pose best = null;
        for (Pose b : allBalls) {
            boolean skipped = false;
            for (Pose s : skip) if (s.distance(b) < radius) { skipped = true; break; }
            if (skipped) continue;
            if (best == null || from.distance(b) < from.distance(best)) best = b;
        }
        return best;
    }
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
                ? "FIXED_PITCH_DEG " + FIXED_PITCH_DEG + " doesn't point at the floor, make it more negative"
                : "can't see the floor: camera tilt " + tiltStatus();
        if (!floorMode) return "watching the hive";
        if (lastBall == null) return "no ball: " + why;
        return String.format(java.util.Locale.US, "ball %.0f in away at %.0f deg, field (%.0f, %.0f)",
                lastDistance, lastBearingDeg, lastBall.x(), lastBall.y());
    }
}
