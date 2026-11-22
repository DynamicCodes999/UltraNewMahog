package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker;

/**
 * Picks the launcher RPM from the distance to the hive (same logic as TurretTrackTest).
 * Distance: camera 3D range -> odometry (remembered hive) -> last camera distance -> unknown.
 * Driving toward the hive while the ball flies makes it land as if closer, so that is subtracted.
 */
public class ShotSolver {
    public static double BALL_FLIGHT_SEC = 0.35;
    public static double NO_DISTANCE_RPM = 2450;
    public static double HOLD_DISTANCE_SEC = 2.0;

    private final ShotTable table;
    private double distance = Double.NaN;
    private double shotDistance = Double.NaN;
    private double rpm = NO_DISTANCE_RPM;
    private String source = "none";
    private final ElapsedTime sinceCamera = new ElapsedTime();

    public ShotSolver(ShotTable table) { this.table = table; }

    /** Call once per loop after tracker/turret/motion update. Returns the launcher RPM. */
    public double update(HiveTracker tracker, Turret turret, RobotMotion motion) {
        double cam = tracker.getTargetRangeIn();
        double odo = turret.getOdometryDistance(motion);
        if (!Double.isNaN(cam)) {
            distance = Double.isNaN(distance) || !source.equals("camera") ? cam : 0.7 * distance + 0.3 * cam;
            source = "camera";
            sinceCamera.reset();
        } else if (!Double.isNaN(odo)) {
            distance = odo;
            source = "odometry";
        } else if (!Double.isNaN(distance) && sinceCamera.seconds() < HOLD_DISTANCE_SEC) {
            source = "last seen";
        } else {
            distance = Double.NaN;
            source = "none";
        }
        shotDistance = Double.isNaN(distance) ? Double.NaN
                : Math.max(12, distance - turret.getSpeedTowardTarget(motion) * BALL_FLIGHT_SEC);
        rpm = Double.isNaN(shotDistance) ? NO_DISTANCE_RPM : table.rpmFor(shotDistance);
        return rpm;
    }

    public double getDistance() { return distance; }
    public double getShotDistance() { return shotDistance; }
    public double getRpm() { return rpm; }
    public String getSource() { return source; }

    public String describe() {
        return Double.isNaN(distance) ? "unknown -> " + (int) rpm + " RPM"
                : String.format("%.0f in (%s) -> %.0f RPM", distance, source, rpm);
    }
}
