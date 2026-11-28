package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

/**
 * Hands the auto's final position (and turret angle) to teleop.
 *
 * The fields are static, so they stay in the robot app's memory between OpModes and teleop can
 * start where the robot really is instead of at (0, 0, 0). They're lost if the app restarts or
 * the robot is power cycled.
 *
 * So teleop never starts from a wrong spot, it only uses a pose saved less than MAX_AGE_SEC ago,
 * and only once. The next teleop without an auto starts fresh.
 */
public class PoseStorage {
    /** Teleop ignores a saved pose older than this. The gap after an auto is usually 10 to 30 s. */
    public static double MAX_AGE_SEC = 120;

    public static Pose lastPose = null;
    public static double turretAngleDeg = 0;
    public static boolean valid = false;
    /** The alliance the last auto ran as (null if none), so teleop starts on the same one. Kept until the app restarts. */
    public static Alliance alliance = null;
    private static long savedAtNanos = 0;

    /** Autos call this every loop, so a crash or early stop still leaves the latest spot. */
    public static void save(Pose pose, double turretDeg) {
        if (pose == null) return;
        lastPose = pose;
        turretAngleDeg = turretDeg;
        valid = true;
        savedAtNanos = System.nanoTime();
    }

    /** Seconds since the auto last saved, or infinity if it never did. */
    public static double ageSec() {
        return valid ? (System.nanoTime() - savedAtNanos) / 1e9 : Double.POSITIVE_INFINITY;
    }

    /** True if there's a recent auto pose teleop may use. */
    public static boolean isFresh() {
        return valid && lastPose != null && ageSec() < MAX_AGE_SEC;
    }

    /** Teleop calls this after using the pose, so a later teleop can't use it again. */
    public static void consume() {
        valid = false;
    }
}
