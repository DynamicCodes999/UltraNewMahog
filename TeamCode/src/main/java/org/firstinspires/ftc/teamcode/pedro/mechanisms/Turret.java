package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker;

/**
 * Turret on an Axon in regular servo mode (a position servo, like cameraTilt), aimed by the
 * Limelight that rides on it. The camera turns with the turret, so a tag's tx is the aiming error.
 *
 * The servo goes to the angle it's told, so the turret always knows where it points, and the
 * limits are exact: it's never sent past LEFT_LIMIT_POS / RIGHT_LIMIT_POS.
 *
 * Before it can move, set it up with the TurretServoTune TeleOp and copy SERVO_FORWARD_POS,
 * SERVO_RANGE_DEG, SERVO_DIRECTION, LEFT_LIMIT_POS and RIGHT_LIMIT_POS in here. Until all five
 * are filled in it stays still.
 *
 * How it aims: each camera frame is 20 to 60 ms old when it arrives. On a new frame it works out
 *     hive direction = turret angle when the frame was taken - tx
 * and between frames it adds how far the robot has turned (Pinpoint) and how far the hive has
 * slid in the picture from the robot driving, then sends the servo to that direction, a little
 * ahead to make up for the servo's travel time.
 *
 * States:
 *   OFF       tracking turned off: holds its angle on the robot
 *   MANUAL    dpad
 *   LOCKED    tags visible
 *   COAST     tags lost < COAST_SEC: aim where the hive should be
 *   ODOMETRY  tags lost: aim at the remembered hive position (needs Pedro)
 *   HOLD      tags lost: hold the direction the hive was last seen in (or where you let go of the
 *             dpad), turning against the robot as it turns
 *   FORWARD   tags lost, with setForwardWhenLost(true): face straight forward and lock there.
 *             After a dpad move it first holds where you let go for MANUAL_GRACE_SEC, and after
 *             losing the tags it keeps pointing at the hive for LOST_KEEP_AIM_SEC.
 *   SEARCH    not used with the position servo (kept so old code still compiles)
 */
public class Turret {

    public enum State { OFF, MANUAL, LOCKED, COAST, ODOMETRY, HOLD, SEARCH, FORWARD }

    // ---- Servo setup (from TurretServoTune) ----
    // Cleared 12/10/26 to measure again. NaN = not measured yet, and the turret stays still until
    // these three and the two limits below are all filled in. Old numbers: forward 0.730,
    // range 333, direction 1, left limit 1.00, right limit 0.340.
    /** Servo position with the turret pointing straight forward. NaN = not set up, the turret stays still. */
    public static double SERVO_FORWARD_POS = Double.NaN;   // was 0.730
    /** Turret degrees for the whole servo travel (position 0 to 1). Axon servo mode is up to 355.
     *  Too big is the safe side: the turret then turns less than asked. */
    public static double SERVO_RANGE_DEG = Double.NaN;   // was 333
    /** +1 if a higher servo position turns the turret left (counter-clockwise from above), -1 if right. */
    public static double SERVO_DIRECTION = Double.NaN;   // was 1
    /** Pulse widths for the Axon's full travel (its spec is 500 to 2500 us). */
    public static double PWM_MIN_US = 500, PWM_MAX_US = 2500;
    /** How fast the turret really turns, deg/s, used to guess where it is while it's still moving. */
    public static double SERVO_SPEED_DEG_PER_SEC = 450;
    /** Aim this far ahead in time to make up for the servo's travel and the loop, seconds. */
    public static double SERVO_LAG_SEC = 0.06;

    // ---- Limits ----
    /**
     * Turret limits as servo positions, measured on the robot: the servo is never sent past them,
     * by hand or by itself. USE_LIMITS = false allows the servo's whole travel (0 to 1).
     */
    public static boolean USE_LIMITS = true;
    public static double LEFT_LIMIT_POS = Double.NaN, RIGHT_LIMIT_POS = Double.NaN;   // were 1.00 and 0.340

    // ---- Aim ----
    /** How far the Limelight sits left of the shooter's center line, inches (negative if right).
     *  The camera then has to see the target a little right of center for the shooter to point
     *  straight at it. */
    public static double CAMERA_LEFT_OF_SHOOTER_IN = 4.625;
    /** Distance used for that correction when there's no 3D range. */
    public static double TYPICAL_SHOT_RANGE_IN = 60.0;
    /** Each loop the aim moves this part of the way to the newest answer (1 = all the way).
     *  Lower is smoother but slower. */
    public static double AIM_FILTER = 0.6;
    /** Don't move the servo for aim changes smaller than this (camera noise). */
    public static double AIM_DEADBAND_DEG = 0.5;
    /** Locked and within this of the hive for ON_TARGET_LOOPS loops = ready to shoot. */
    public static double ON_TARGET_DEG = 2.0;
    public static int ON_TARGET_LOOPS = 2;
    /** Dpad speed at full stick, deg/s. drive sends 0.5, so 60 deg/s. */
    public static double MANUAL_DEG_PER_SEC = 120;

    // ---- Shoot while moving (needs Pedro) ----
    public static boolean LEAD_ENABLED = true;
    /** Ball's horizontal speed leaving the launcher, in/s. Tune with real shots. */
    public static double BALL_SPEED_IN_PER_SEC = 300;
    public static double MAX_LEAD_DEG = 20;
    /** Predict how the hive moves in the picture as the robot drives (needs the Pinpoint). */
    public static boolean TRANSLATION_PREDICT = true;
    /** Closest range used for that prediction, so it doesn't blow up right under the hive. */
    public static double PREDICT_MIN_RANGE_IN = 24;

    // ---- Lost target ----
    /** If the tags are gone for less than this, keep aiming where the hive was. */
    public static double COAST_SEC = 0.5;
    /** With setForwardWhenLost: after a dpad move with no tags, hold there this long before facing forward. */
    public static double MANUAL_GRACE_SEC = 1.5;
    /** With setForwardWhenLost: after losing the tags, keep pointing at the hive this long before
     *  facing forward, so a tag blinking out at speed doesn't swing it forward and back. */
    public static double LOST_KEEP_AIM_SEC = 2.0;

    private final Servo servo;
    private State state = State.OFF;
    private boolean trackingEnabled = true;
    private boolean forwardWhenLost = false;

    private final ElapsedTime lostTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceManual = new ElapsedTime();
    private double error = 0;
    private int onTargetCount = 0;
    private boolean atWireLimit = false;

    // Angles: where the servo is told to go, and where the turret is now (it takes a moment to get there).
    private double targetDeg = 0, angleDeg = 0, turretSpeedDps = 0;
    private double zeroOffsetDeg = 0;   // from rezero()
    private boolean sentOnce = false;

    // Recent turret angles and robot headings, to look up where things were pointing when a frame was taken.
    private static final int HIST = 64;
    private final long[] histT = new long[HIST];
    private final double[] histAngle = new double[HIST], histHeading = new double[HIST];
    private int histN = 0, histI = 0;
    private double leadDeg = 0;
    private double transSinceFrameDeg = 0;   // how far the hive slid in the picture since the last frame, from driving

    // Where the hive was last seen
    private double seenBearingRobotDeg = 0, seenHeadingDeg = 0;
    private double frameTx = 0, frameAngle = 0, frameHeading = 0;
    private boolean haveFrame = false, haveBearing = false;
    private boolean hiveFieldKnown = false;
    private double hiveFieldX = 0, hiveFieldY = 0;

    // Hold target
    private double holdAngleDeg = 0, holdHeadingDeg = 0;
    private boolean holdFieldFixed = false;
    private boolean manualHold = false;

    private double leftLimitDeg = Double.NaN, rightLimitDeg = Double.NaN;

    // Lead for this OpMode only (statics would carry over into the next OpMode). Defaults = the statics.
    private boolean leadOn = LEAD_ENABLED;
    private double leadBallSpeed = BALL_SPEED_IN_PER_SEC, leadGain = 1.0, leadReleaseDelaySec = 0;

    public Turret(HardwareMap hardwareMap, String servoName) {
        servo = hardwareMap.get(Servo.class, servoName);
        configurePwm(servo);
        // Every match starts with the turret facing straight forward, which is angle 0. The servo
        // isn't sent anywhere until the first update(), so INIT doesn't move it.
    }

    // ---------------- servo setup helpers (also used by drivetest and TurretServoTune) ----------------

    /** Full Axon travel. */
    public static void configurePwm(Servo s) {
        if (s instanceof PwmControl) ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
    }

    /** All the numbers from TurretServoTune have been filled in (the limits too, if they're used). */
    public static boolean isServoSetUp() {
        return !Double.isNaN(SERVO_FORWARD_POS) && !Double.isNaN(SERVO_RANGE_DEG) && !Double.isNaN(SERVO_DIRECTION)
                && (!USE_LIMITS || (!Double.isNaN(LEFT_LIMIT_POS) && !Double.isNaN(RIGHT_LIMIT_POS)));
    }

    /** Servo position for a turret angle (deg, + = left). */
    public static double servoPositionFor(double angleDeg) {
        return Range.clip(SERVO_FORWARD_POS + SERVO_DIRECTION * angleDeg / SERVO_RANGE_DEG, 0, 1);
    }

    /** Turret angle (deg, + = left) at a servo position. */
    public static double angleForPosition(double pos) {
        return (pos - SERVO_FORWARD_POS) * SERVO_RANGE_DEG / SERVO_DIRECTION;
    }

    /** The limits as angles (deg, + = left), from the limit positions. */
    public static double minLimitDeg() {
        double a = angleForPosition(USE_LIMITS ? LEFT_LIMIT_POS : 1), b = angleForPosition(USE_LIMITS ? RIGHT_LIMIT_POS : 0);
        return Math.min(a, b);
    }
    public static double maxLimitDeg() {
        double a = angleForPosition(USE_LIMITS ? LEFT_LIMIT_POS : 1), b = angleForPosition(USE_LIMITS ? RIGHT_LIMIT_POS : 0);
        return Math.max(a, b);
    }

    // ---------------- settings ----------------

    /** True once the servo is set up: the turret knows its angle (there's no separate encoder now). */
    public boolean hasEncoder() { return isServoSetUp(); }

    public void setTrackingEnabled(boolean enabled) { trackingEnabled = enabled; }
    public boolean isTrackingEnabled() { return trackingEnabled; }

    /** true: with no tags in view, face straight forward and lock there (instead of odometry aim or holding). */
    public void setForwardWhenLost(boolean on) { forwardWhenLost = on; }

    /**
     * Call once per loop, after tracker.update() and motion.update().
     * @param manualPower dpad (-1..1, + turns right), 0 when not used
     */
    public void update(HiveTracker tracker, RobotMotion motion, double manualPower) {
        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();
        if (!isServoSetUp()) {
            state = State.OFF;
            tracker.setCameraYawDeg(Double.NaN);
            return;
        }

        // Where the turret is now: heading for the target at the servo's speed.
        double prev = angleDeg;
        double stepMax = SERVO_SPEED_DEG_PER_SEC * dt;
        angleDeg += Range.clip(targetDeg - angleDeg, -stepMax, stepMax);
        turretSpeedDps = (angleDeg - prev) / dt;

        // How fast the hive's direction on the robot changes, deg/s, + = left: driving to the
        // camera's right slides it left, the robot turning left slides it right.
        double transRateDps = 0;
        if (TRANSLATION_PREDICT && motion.hasOdometry()) {
            double a = Math.toRadians(angleDeg);
            double vRight = motion.getRobotVxForward() * Math.sin(a) - motion.getRobotVyLeft() * Math.cos(a);
            double r = tracker.getTargetRangeIn();
            if (Double.isNaN(r)) r = getOdometryDistance(motion);
            if (Double.isNaN(r)) r = TYPICAL_SHOT_RANGE_IN;
            transRateDps = Math.toDegrees(vRight / Math.max(PREDICT_MIN_RANGE_IN, r));
        }
        transSinceFrameDeg += transRateDps * dt;
        double bearingRateDps = transRateDps - motion.getYawRateDegPerSec();
        double leadRange = tracker.getTargetRangeIn();
        if (Double.isNaN(leadRange)) leadRange = getOdometryDistance(motion);
        if (Double.isNaN(leadRange)) leadRange = TYPICAL_SHOT_RANGE_IN;
        leadDeg = computeLeadDeg(motion, leadRange);
        double heading = motion.getHeadingDeg();

        State before = state;
        double desired;
        boolean aiming = false;   // camera or odometry aim: smoothed. Holds and forward: go straight there.
        if (manualPower != 0) {
            state = State.MANUAL;
            desired = targetDeg - manualPower * MANUAL_DEG_PER_SEC * dt;
            setHold(desired, heading, true);   // let go: it holds right here
            manualHold = true;
            sinceManual.reset();
        } else if (!trackingEnabled) {
            if (before != State.OFF) setHold(targetDeg, heading, false);
            holdFieldFixed = false;
            state = State.OFF;
            desired = holdTarget(heading);
        } else if (tracker.hasTarget() || (haveFrame && lostTimer.seconds() < COAST_SEC)) {
            if (tracker.hasTarget() && tracker.isNewFrame()) {
                double ageMs = tracker.getFrameAgeMs();
                frameTx = tracker.getRawTx() - cameraOffsetDeg(tracker.getTargetRangeIn());
                frameAngle = historyAngle(ageMs);
                frameHeading = historyHeading(ageMs, heading);
                haveFrame = true;
                transSinceFrameDeg = transRateDps * ageMs / 1000.0;   // it already slid this much while the picture was on its way
                seenBearingRobotDeg = frameAngle - frameTx;
                seenHeadingDeg = frameHeading;
                haveBearing = true;
                rememberHiveOnField(tracker, motion);
            }
            if (tracker.hasTarget()) { lostTimer.reset(); manualHold = false; }
            // Where the hive is now, + = right of the camera.
            double e = frameTx + (heading - frameHeading) + (angleDeg - frameAngle) - transSinceFrameDeg - leadDeg;
            state = tracker.hasTarget() ? State.LOCKED : State.COAST;
            error = e;
            desired = angleDeg - e + bearingRateDps * SERVO_LAG_SEC;
            aiming = true;
        } else if (forwardWhenLost && manualHold && sinceManual.seconds() < MANUAL_GRACE_SEC) {
            state = State.HOLD;   // just let go of the dpad: hold there so the camera can find the tags
            desired = holdTarget(heading);
        } else if (forwardWhenLost && !manualHold && haveBearing
                && lostTimer.seconds() < COAST_SEC + LOST_KEEP_AIM_SEC) {
            // Just lost the tags: keep pointing at the hive so the camera finds it again fast.
            if (motion.hasOdometry() && hiveFieldKnown) {
                state = State.ODOMETRY;
                desired = odometryBearing(motion) + leadDeg + bearingRateDps * SERVO_LAG_SEC;
                aiming = true;
            } else {
                if (before != State.HOLD) setHold(seenBearingRobotDeg, seenHeadingDeg, true);
                state = State.HOLD;
                desired = holdTarget(heading);
            }
        } else if (forwardWhenLost) {
            state = State.FORWARD;   // no tags for a while: straight forward, locked on the robot
            manualHold = false;
            desired = 0;
        } else if (motion.hasOdometry() && hiveFieldKnown) {
            state = State.ODOMETRY;
            desired = odometryBearing(motion) + leadDeg + bearingRateDps * SERVO_LAG_SEC;
            aiming = true;
        } else {
            if (before != State.HOLD) {
                if (manualHold || !haveBearing) setHold(targetDeg, heading, true);
                else setHold(seenBearingRobotDeg, seenHeadingDeg, true);
            }
            state = State.HOLD;
            desired = holdTarget(heading);
        }

        // Inside the limits, picking whichever way round (+-360) is closest.
        double inside = insideLimits(desired);
        atWireLimit = Math.abs(inside - desired) > 0.5 && Math.abs(inside - desired) < 359;
        if (state != State.LOCKED && state != State.COAST) error = angleDeg - inside;

        if (aiming) {
            double step = AIM_FILTER * (inside - targetDeg);
            if (Math.abs(inside - targetDeg) >= AIM_DEADBAND_DEG || atWireLimit) targetDeg += step;
        } else {
            targetDeg = inside;
        }
        targetDeg = Range.clip(targetDeg, minAngle(), maxAngle());

        double pos = servoPositionFor(targetDeg + zeroOffsetDeg);
        if (!sentOnce || Math.abs(pos - servo.getPosition()) > 1e-4) servo.setPosition(pos);
        sentOnce = true;

        boolean onTarget = state == State.LOCKED && Math.abs(error) < ON_TARGET_DEG;
        onTargetCount = onTarget ? onTargetCount + 1 : 0;

        histT[histI] = System.nanoTime();
        histAngle[histI] = angleDeg;
        histHeading[histI] = heading;
        histI = (histI + 1) % HIST;
        histN = Math.min(histN + 1, HIST);

        // Tell the tracker which way the camera points on the field, for its next picture.
        tracker.setCameraYawDeg(heading + angleDeg);
    }

    // ---------------------------------------------------------------

    private double holdTarget(double heading) {
        return holdAngleDeg - (holdFieldFixed ? heading - holdHeadingDeg : 0);
    }

    private void setHold(double angle, double heading, boolean fieldFixed) {
        holdAngleDeg = angle;
        holdHeadingDeg = heading;
        holdFieldFixed = fieldFixed;
    }

    /** Hive direction on the robot from odometry, deg (+ = left). */
    private double odometryBearing(RobotMotion motion) {
        double bearingField = Math.toDegrees(Math.atan2(hiveFieldY - motion.getY(), hiveFieldX - motion.getX()));
        return bearingField - Math.toDegrees(motion.getFieldHeadingRad());
    }

    /** The equivalent angle (+-360) inside the limits closest to where it points, or the nearest limit. */
    private double insideLimits(double desiredDeg) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double cand = desiredDeg + 360 * k;
            if (cand < minAngle() || cand > maxAngle()) continue;
            if (Double.isNaN(best) || Math.abs(cand - angleDeg) < Math.abs(best - angleDeg)) best = cand;
        }
        if (!Double.isNaN(best)) return best;
        // Nothing fits: the limit on the shorter way round.
        double wrapped = desiredDeg;
        while (wrapped > 180) wrapped -= 360;
        while (wrapped < -180) wrapped += 360;
        return Range.clip(wrapped, minAngle(), maxAngle());
    }

    private double minAngle() {
        double m = minLimitDeg();
        return Double.isNaN(rightLimitDeg) ? m : Math.max(m, -rightLimitDeg);
    }

    private double maxAngle() {
        double m = maxLimitDeg();
        return Double.isNaN(leftLimitDeg) ? m : Math.min(m, leftLimitDeg);
    }

    /** Turret angle ageMs ago (newest sample at or before that time). */
    private double historyAngle(double ageMs) { return history(histAngle, ageMs, angleDeg); }
    private double historyHeading(double ageMs, double now) { return history(histHeading, ageMs, now); }

    private double history(double[] vals, double ageMs, double fallback) {
        if (histN == 0) return fallback;
        long when = System.nanoTime() - (long) (ageMs * 1e6);
        for (int k = 1; k <= histN; k++) {
            int i = (histI - k + HIST) % HIST;
            if (histT[i] <= when || k == histN) return vals[i];
        }
        return fallback;
    }

    /** Angle the target appears right of camera center when the shooter is aimed at it. */
    private double cameraOffsetDeg(double rangeIn) {
        if (CAMERA_LEFT_OF_SHOOTER_IN == 0) return 0;
        double r = (Double.isNaN(rangeIn) || rangeIn < 12) ? TYPICAL_SHOT_RANGE_IN : rangeIn;
        return Math.toDegrees(Math.atan2(CAMERA_LEFT_OF_SHOOTER_IN, r));
    }

    /**
     * Shoot-while-moving settings for this OpMode (MoveShootTest tunes them live).
     * ballSpeedInPerSec: the ball's speed leaving the launcher; slower = more lead.
     * gain: multiplies the lead (1 = the plain math).
     * releaseDelaySec: time from "aimed" to the ball actually leaving; the robot keeps sliding
     * sideways that long, so it adds that much more lead.
     */
    public void setLead(boolean on, double ballSpeedInPerSec, double gain, double releaseDelaySec) {
        leadOn = on;
        leadBallSpeed = Math.max(50, ballSpeedInPerSec);
        leadGain = gain;
        leadReleaseDelaySec = Math.max(0, releaseDelaySec);
    }

    /** Aim this far left (+) of the hive to cancel the robot's sideways motion. */
    private double computeLeadDeg(RobotMotion motion, double rangeIn) {
        if (!leadOn || !motion.hasOdometry()) return 0;
        double a = Math.toRadians(angleDeg);
        double vRight = motion.getRobotVxForward() * Math.sin(a) - motion.getRobotVyLeft() * Math.cos(a);
        double lead = leadGain * Math.toDegrees(Math.asin(Range.clip(vRight / leadBallSpeed, -1, 1)));
        if (leadReleaseDelaySec > 0) {
            lead += Math.toDegrees(Math.atan2(vRight * leadReleaseDelaySec, Math.max(PREDICT_MIN_RANGE_IN, rangeIn)));
        }
        return Range.clip(lead, -MAX_LEAD_DEG, MAX_LEAD_DEG);
    }

    /** Robot speed sideways across the turret's aim, in/s (+ = to the right). 0 without Pedro. */
    public double getSpeedAcrossTarget(RobotMotion motion) {
        if (!motion.hasOdometry()) return 0;
        double a = Math.toRadians(angleDeg);
        return motion.getRobotVxForward() * Math.sin(a) - motion.getRobotVyLeft() * Math.cos(a);
    }

    /** With odometry + a 3D range, store where the hive is on the field. */
    private void rememberHiveOnField(HiveTracker tracker, RobotMotion motion) {
        double range = tracker.getTargetRangeIn();
        if (!motion.hasOdometry() || Double.isNaN(range)) return;
        double dir = motion.getFieldHeadingRad() + Math.toRadians(seenBearingRobotDeg);
        double x = motion.getX() + range * Math.cos(dir);
        double y = motion.getY() + range * Math.sin(dir);
        if (!hiveFieldKnown) {
            hiveFieldX = x; hiveFieldY = y; hiveFieldKnown = true;
        } else {
            hiveFieldX = 0.9 * hiveFieldX + 0.1 * x;
            hiveFieldY = 0.9 * hiveFieldY + 0.1 * y;
        }
    }

    // ---------------------------------------------------------------

    /** Why the turret isn't moving, or null if it's fine. */
    public String safetyStop() {
        return isServoSetUp() ? null : "not set up. Run TurretServoTune and copy the numbers into Turret.java.";
    }

    /** Setup note for telemetry, or null. */
    public String encoderNote() {
        return isServoSetUp() ? null : "Turret servo not set up: run TurretServoTune, then copy the numbers into Turret.java.";
    }

    /** For telemetry. */
    public String encoderDirection() { return "position servo"; }

    /**
     * Keeps the turret within leftDeg to the left and rightDeg to the right of straight forward,
     * on top of the limits.
     */
    public void setRange(double leftDeg, double rightDeg) {
        leftLimitDeg = Math.abs(leftDeg);
        rightLimitDeg = Math.abs(rightDeg);
    }

    /** True when the hive is past the end of the turret's range, so it's held at a limit. */
    public boolean atRangeLimit() { return atWireLimit; }

    /** For teleop after an auto: the turret is still where the auto left it. */
    public void startFrom(double turretDeg) {
        targetDeg = angleDeg = Range.clip(turretDeg, minAngle(), maxAngle());
        holdAngleDeg = targetDeg;
    }

    /** Call with the turret pointing straight forward: sets that as angle 0. */
    public void rezero() {
        zeroOffsetDeg += targetDeg;
        targetDeg = angleDeg = 0;
        holdAngleDeg = 0;
    }

    public State getState() { return state; }

    /** Centered on the target for ON_TARGET_LOOPS loops in a row. */
    public boolean isSteadyOnTarget() { return onTargetCount >= ON_TARGET_LOOPS; }

    public double getLeadDeg() { return leadDeg; }

    /** Aiming error right now, degrees (+ = target is to the right). */
    public double getErrorDeg() { return error; }

    /** Servo position sent this loop (0 to 1). */
    public double getPower() { return servo.getPosition(); }

    /** Robot speed toward the hive along the turret's aim, in/s (positive is closing in). 0 without Pedro. */
    public double getSpeedTowardTarget(RobotMotion motion) {
        if (!motion.hasOdometry()) return 0;
        double a = Math.toRadians(angleDeg);
        return motion.getRobotVxForward() * Math.cos(a) + motion.getRobotVyLeft() * Math.sin(a);
    }

    /**
     * For autos: tells the turret where the hive is on the field so it can aim from odometry
     * before the camera sees any tags. Camera sightings keep correcting it.
     */
    public void setHiveFieldPosition(double x, double y) {
        hiveFieldX = x;
        hiveFieldY = y;
        hiveFieldKnown = true;
    }

    /** Current turret angle, degrees (0 = straight forward, + = left). */
    public double getAngleDeg() { return angleDeg; }
    /** Where the servo is told to go, degrees. */
    public double getTargetDeg() { return targetDeg; }
    /** How fast the turret is turning, deg/s, + = left (estimated from the servo's speed). */
    public double getSpeedDegPerSec() { return turretSpeedDps; }

    /** Distance to the remembered hive position from odometry, inches (NaN if unknown). */
    public double getOdometryDistance(RobotMotion motion) {
        if (!hiveFieldKnown || !motion.hasOdometry()) return Double.NaN;
        return Math.hypot(hiveFieldX - motion.getX(), hiveFieldY - motion.getY());
    }

    /** End of the OpMode. A position servo just stays where it is. */
    public void stop() { }

    public void addTelemetry(Telemetry telemetry) {
        if (!isServoSetUp()) telemetry.addLine("TURRET NOT SET UP: run TurretServoTune, copy the numbers into Turret.java.");
        if (atWireLimit) telemetry.addLine("Turret at its limit: the hive is past its range. Turn the robot.");
        telemetry.addData("Turret", "%s, %.1f deg off", state, error);
        telemetry.addData("Turret angle", "%.1f deg, going to %.1f (servo %.3f)", angleDeg, targetDeg, servo.getPosition());
        if (leadDeg != 0) telemetry.addData("Lead", "%.1f deg", leadDeg);
        if (hiveFieldKnown) telemetry.addData("Hive at", "x %.1f, y %.1f", hiveFieldX, hiveFieldY);
    }
}
