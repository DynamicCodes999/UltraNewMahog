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
 * BALL_PIPELINE, and a way to see the floor: a tilt servo named "cameraTilt" (optional).
 * Without the tilt servo the camera points up at the hive and can't see the floor, so
 * canSeeFloor() is false and the auto skips ball hunting.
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
    public static double MIN_BLOB_AREA = 0.05;   // % of image, ignore specks
    public static double MAX_BALL_DISTANCE_IN = 72;

    private final Limelight3A limelight;
    private final Servo tilt;
    private boolean floorMode = false;
    private final ElapsedTime sinceSwitch = new ElapsedTime();

    private Pose lastBall = null;
    private double lastDistance = Double.NaN, lastBearingDeg = Double.NaN;
    private int blobsSeen = 0;

    public BallFinder(HardwareMap hardwareMap, Limelight3A limelight) {
        this.limelight = limelight;
        Servo t;
        try { t = hardwareMap.get(Servo.class, "cameraTilt"); } catch (Exception e) { t = null; }
        tilt = t;
        if (tilt != null) tilt.setPosition(TILT_UP_POS);
    }

    public boolean hasTilt() { return tilt != null; }

    /** The lowest ray the camera can see must point below the horizon to see the floor. */
    public boolean canSeeFloor() {
        double pitch = hasTilt() ? PITCH_DOWN_DEG : PITCH_UP_DEG;
        return pitch - HALF_VFOV_DEG < -5;
    }

    public void lookAtFloor() {
        if (floorMode) return;
        floorMode = true;
        limelight.pipelineSwitch(BALL_PIPELINE);
        if (tilt != null) tilt.setPosition(TILT_DOWN_POS);
        sinceSwitch.reset();
        lastBall = null;
    }

    public void lookAtHive() {
        if (!floorMode) return;
        floorMode = false;
        limelight.pipelineSwitch(HIVE_PIPELINE);
        if (tilt != null) tilt.setPosition(TILT_UP_POS);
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
        if (!floorMode || !isSettled()) return null;
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getPipelineIndex() != BALL_PIPELINE) return null;
        List<LLResultTypes.ColorResult> blobs = r.getColorResults();
        if (blobs == null) return null;

        double pitch = hasTilt() ? PITCH_DOWN_DEG : PITCH_UP_DEG;
        double best = Double.MAX_VALUE;
        for (LLResultTypes.ColorResult b : blobs) {
            if (b.getTargetArea() < MIN_BLOB_AREA) continue;
            blobsSeen++;
            double down = -(pitch + b.getTargetYDegrees());       // degrees below horizontal
            if (down < 2) continue;                                // at/above horizon: not on the floor
            double dist = (CAMERA_HEIGHT_IN - BALL_RADIUS_IN) / Math.tan(Math.toRadians(down));
            if (dist > MAX_BALL_DISTANCE_IN || dist >= best) continue;
            best = dist;
            double bearing = turretDeg - b.getTargetXDegrees();   // tx + = right, angles + = left
            lastDistance = dist;
            lastBearingDeg = bearing;
            // camera position on the field
            double turret = Math.toRadians(turretDeg) + robot.heading();
            double h = robot.heading();
            double camX = robot.x() + CAMERA_FORWARD_IN * Math.cos(h) - CAMERA_LEFT_IN * Math.sin(h);
            double camY = robot.y() + CAMERA_FORWARD_IN * Math.sin(h) + CAMERA_LEFT_IN * Math.cos(h);
            double dir = turret - Math.toRadians(b.getTargetXDegrees());
            lastBall = new Pose(camX + dist * Math.cos(dir), camY + dist * Math.sin(dir), dir);
        }
        return lastBall;
    }

    public Pose lastBall() { return lastBall; }
    public int blobsSeen() { return blobsSeen; }

    public String describe() {
        if (!canSeeFloor()) return "camera can't see the floor (no tilt servo 'cameraTilt')";
        if (!floorMode) return "watching the hive";
        if (lastBall == null) return "looking at the floor: " + blobsSeen + " blobs, no ball";
        return String.format("ball %.0f in away, %.0f deg -> field (%.0f, %.0f)",
                lastDistance, lastBearingDeg, lastBall.x(), lastBall.y());
    }
}
