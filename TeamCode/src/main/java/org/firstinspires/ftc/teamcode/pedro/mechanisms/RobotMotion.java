package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Where the robot is and how it is moving, for the turret.
 *
 *  - Control Hub IMU ("imu"): always used. Gives heading and turn rate so the turret can
 *    counter-rotate when the robot spins, and keep aiming during short camera dropouts.
 *  - Pedro Pathing localizer: used automatically once Constants.create() returns a tuned
 *    Follower. Gives field position + velocity, which unlocks shooting while moving (lead)
 *    and aiming at the remembered hive position when the camera can't see it.
 *
 * Only the localizer is used, not the Follower's drive control, so Pedro never fights the
 * driver for the drive motors.
 */
public class RobotMotion {

    // How the Control Hub is mounted on the robot. Change to match your robot.
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    private final IMU imu;
    private Localizer localizer = null;
    /** False when an auto's Follower owns the localizer (Follower.update() already updates it). */
    private boolean updateLocalizer = true;

    private double imuHeadingDeg = 0;
    private double yawRateDegPerSec = 0;

    private double x = 0, y = 0, headingRad = 0;   // Pedro field pose (inches, radians)
    private double fieldVx = 0, fieldVy = 0;       // Pedro field velocity (in/s)
    private double robotVx = 0, robotVy = 0;       // same velocity in robot frame (forward, left)

    public RobotMotion(HardwareMap hardwareMap) {
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        imu.resetYaw();

        try {
            Follower follower = Constants.create(hardwareMap);
            if (follower != null) localizer = follower.localizer;
        } catch (Exception e) {
            localizer = null; // Pedro not set up yet: run on IMU only
        }
    }

    /**
     * For autos: share the auto's Follower instead of making a second one (two Pinpoint drivers
     * on one device would fight). Call follower.update() yourself before update().
     */
    public RobotMotion(HardwareMap hardwareMap, Follower follower) {
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        imu.resetYaw();
        if (follower != null) {
            localizer = follower.localizer;
            updateLocalizer = false;
        }
    }

    /** Call once per loop. */
    public void update() {
        imuHeadingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        yawRateDegPerSec = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;

        if (localizer != null) {
            if (updateLocalizer) localizer.update();
            Pose pose = localizer.pose();
            Velocity v = localizer.velocity();
            x = pose.x();
            y = pose.y();
            headingRad = pose.heading();
            fieldVx = v.vx;
            fieldVy = v.vy;
            double c = Math.cos(headingRad), s = Math.sin(headingRad);
            robotVx = fieldVx * c + fieldVy * s;   // forward
            robotVy = -fieldVx * s + fieldVy * c;  // left
        }
    }

    /**
     * Move Pedro's idea of where the robot is (teleop start from the auto's end spot, or an
     * AprilTag position fix). Only when this RobotMotion owns the localizer (teleop).
     */
    public void setPose(Pose pose) {
        if (localizer == null || pose == null) return;
        localizer.setPose(pose);
        x = pose.x();
        y = pose.y();
        headingRad = pose.heading();
    }

    /** Pedro field pose right now (null without odometry). */
    public Pose getPose() {
        return localizer == null ? null : new Pose(x, y, headingRad);
    }

    /** Robot speed, in/s (0 without odometry). */
    public double getSpeedInPerSec() { return Math.hypot(fieldVx, fieldVy); }

    /** True once Pedro is tuned and giving a field position. */
    public boolean hasOdometry() { return localizer != null; }

    /** Heading for short-term turret prediction (IMU, degrees, CCW positive). */
    public double getHeadingDeg() { return imuHeadingDeg; }

    /** Robot turn rate (IMU, deg/s, CCW positive). */
    public double getYawRateDegPerSec() { return yawRateDegPerSec; }

    // Pedro field pose (only valid when hasOdometry())
    public double getX() { return x; }
    public double getY() { return y; }
    public double getFieldHeadingRad() { return headingRad; }

    /** Robot velocity in its own frame, in/s (only valid when hasOdometry()). */
    public double getRobotVxForward() { return robotVx; }
    public double getRobotVyLeft() { return robotVy; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("IMU", "heading %.1f  turn %.0f deg/s", imuHeadingDeg, yawRateDegPerSec);
        if (hasOdometry()) {
            telemetry.addData("Pedro", "x %.1f y %.1f h %.0f  v %.0f,%.0f in/s",
                    x, y, Math.toDegrees(headingRad), robotVx, robotVy);
        } else {
            telemetry.addData("Pedro", "not tuned yet (Constants.create returns null)");
        }
    }
}
