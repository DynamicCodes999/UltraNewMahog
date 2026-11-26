package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.pedropathing.math.Pose;

/**
 * Hands the auto's final position (and turret angle) to teleop.
 *
 * "static" means it lives in the robot app's memory between OpModes, so when the auto ends and
 * teleop starts, teleop can pick up exactly where the robot really is instead of (0, 0, 0).
 * It is lost if the robot app restarts / the robot is power-cycled.
 *
 * Safety rules, so teleop never starts from a WRONG spot:
 *   - teleop only uses it if the auto saved it less than MAX_AGE_SEC ago,
 *   - it can only be used ONCE (the next teleop without an auto starts fresh).
 */
public class PoseStorage {
    /** Teleop ignores a saved pose older than this (a normal auto -> teleop gap is ~10-30 s). */
    public static double MAX_AGE_SEC = 120;

    public static Pose lastPose = null;
    public static double turretAngleDeg = 0;
    public static boolean valid = false;
    private static long savedAtNanos = 0;

    /** Autos: call every loop (so a crash or early stop still leaves the latest spot). */
    public static void save(Pose pose, double turretDeg) {
        if (pose == null) return;
        lastPose = pose;
        turretAngleDeg = turretDeg;
        valid = true;
        savedAtNanos = System.nanoTime();
    }

    /** Seconds since the auto last saved (huge if never). */
    public static double ageSec() {
        return valid ? (System.nanoTime() - savedAtNanos) / 1e9 : Double.POSITIVE_INFINITY;
    }

    /** True if there's a recent auto pose teleop may use. */
    public static boolean isFresh() {
        return valid && lastPose != null && ageSec() < MAX_AGE_SEC;
    }

    /** Teleop: use it up (so it can't be used again by a later teleop). */
    public static void consume() {
        valid = false;
    }
}
