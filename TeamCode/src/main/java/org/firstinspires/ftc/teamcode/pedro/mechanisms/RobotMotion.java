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
 * Heading and turn rate let the turret turn against the robot's spin and keep aiming through
 * short camera dropouts. They come from the Pinpoint (Pedro's localizer) when it's set up, since
 * that's tuned for each robot. The Control Hub IMU ("imu") is only the backup: its mounting
 * direction (HUB_LOGO, HUB_USB) has to match the robot, or the turret turns the wrong way when
 * the robot turns.
 *
 * Once Constants.create() returns a Follower, the Pedro localizer adds field position and
 * speed, which the turret needs to shoot while moving and to aim at the remembered hive when
 * the camera can't see it. Only the localizer is used, so Pedro never fights the driver for
 * the drive motors.
 */
public class RobotMotion {

    // How the Control Hub is mounted on the robot. Change to match your robot.
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    private final IMU imu;
    private Localizer localizer = null;
    /** False when an auto's Follower owns the localizer, since Follower.update() already updates it. */
    private boolean updateLocalizer = true;

    /** Use the Pinpoint's heading for the turret when Pedro is set up (otherwise the IMU). */
    public static boolean USE_PINPOINT_HEADING = true;

    private double imuHeadingDeg = 0;
    private double yawRateDegPerSec = 0;
    private double headingDeg = 0, lastRawHeadingDeg = Double.NaN;   // continuous, no jump at 180
    private boolean headingFromPinpoint = false;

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
     * For autos: use the auto's Follower instead of making a second one, since two Pinpoint
     * drivers on one device fight. Call follower.update() before update().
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
        double rawHeading = imuHeadingDeg;
        headingFromPinpoint = false;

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
            if (USE_PINPOINT_HEADING) {
                rawHeading = Math.toDegrees(headingRad);
                yawRateDegPerSec = Math.toDegrees(v.omega);
                headingFromPinpoint = true;
            }
        }
        // Keep the heading continuous so a step from 179 to -179 counts as 2 degrees.
        if (!Double.isNaN(lastRawHeadingDeg)) {
            double d = rawHeading - lastRawHeadingDeg;
            while (d > 180) d -= 360;
            while (d < -180) d += 360;
            headingDeg += d;
        } else {
            headingDeg = rawHeading;
        }
        lastRawHeadingDeg = rawHeading;
    }

    /** "Pinpoint" or "Control Hub IMU", for telemetry. */
    public String headingSource() { return headingFromPinpoint ? "Pinpoint" : "Control Hub IMU"; }

    /**
     * Tells Pedro where the robot is, for starting teleop at the auto's end spot. Only works when
     * this RobotMotion owns the localizer (teleop).
     */
    public void setPose(Pose pose) {
        if (localizer == null || pose == null) return;
        localizer.setPose(pose);
        x = pose.x();
        y = pose.y();
        headingRad = pose.heading();
    }

    /** True once Pedro is set up and giving a field position. */
    public boolean hasOdometry() { return localizer != null; }

    /** Heading for the turret's short-term prediction, degrees, counter-clockwise positive, continuous. */
    public double getHeadingDeg() { return headingDeg; }

    /** Robot turn rate, deg/s, counter-clockwise positive. */
    public double getYawRateDegPerSec() { return yawRateDegPerSec; }

    // Pedro field pose (only valid when hasOdometry())
    public double getX() { return x; }
    public double getY() { return y; }
    public double getFieldHeadingRad() { return headingRad; }

    /** Robot speed forward and left, in/s (only valid when hasOdometry()). */
    public double getRobotVxForward() { return robotVx; }
    public double getRobotVyLeft() { return robotVy; }

    public void addTelemetry(Telemetry telemetry) {
        if (hasOdometry()) {
            telemetry.addData("Robot", "x %.1f, y %.1f, %.0f deg, moving %.0f fwd %.0f left in/s",
                    x, y, Math.toDegrees(headingRad), robotVx, robotVy);
        } else {
            telemetry.addData("Robot", "no position (Pedro isn't set up)");
        }
        telemetry.addData("Heading", "%.1f deg, turning %.0f deg/s (from the %s)", headingDeg, yawRateDegPerSec, headingSource());
    }
}
