package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker;

/**
 * Turret on an Axon servo in continuous mode, aimed by the Limelight that rides ON the turret.
 * Since the camera turns with the turret, the tag's tx IS the aiming error.
 *
 * Works in two levels:
 *   BASIC (now): Limelight + Control Hub IMU. Locks on tx, counter-rotates when the robot spins.
 *   FULL (add Axon encoder wire on analog port "turretEncoder" + tune Pedro):
 *     - knows the turret angle, so it keeps soft limits and never winds the wires,
 *     - COAST: keeps aiming through short camera dropouts (blur / blocked view),
 *     - ODOMETRY: aims at the remembered hive position anywhere on the field when no tags,
 *     - LEAD: shoot while moving, aims ahead to cancel the robot's sideways speed.
 *
 * HOW IT AIMS (no back-and-forth hunting):
 *   The camera only sends ~20-90 pictures a second, and each one is already 20-60 ms old.
 *   So the turret does NOT chase the camera's tx every loop. Instead, on each NEW picture:
 *       hive direction = turret angle WHEN THE PICTURE WAS TAKEN - tx
 *   and between pictures it steers to that direction using its own angle (encoder, or the
 *   power x time estimate), which updates every loop. Robot turning is subtracted with the IMU.
 *
 * States:
 *   OFF       tracking turned off
 *   MANUAL    driver override
 *   LOCKED    tags visible
 *   COAST     tags lost < COAST_SEC: aim where the hive should be (needs encoder)
 *   ODOMETRY  tags lost: aim at remembered hive position (needs encoder + Pedro)
 *   HOLD      tags lost < HOLD_SEC (no encoder): stay put, only counter robot spin
 *   SEARCH    lost longer: sweep back and forth toward where the tags were last seen
 */
public class Turret {

    public enum State { OFF, MANUAL, LOCKED, COAST, ODOMETRY, HOLD, SEARCH }

    /** Flip to -1 if the turret turns AWAY from the tags. (+power should turn it RIGHT.) */
    public static double TRACK_DIRECTION = -1.0; // robot test: +1 turned AWAY from the tags

    /** How far the Limelight sits to the LEFT of the shooter's center line, inches (measure it;
     *  negative if it's to the right). The camera then has to see the target slightly to the
     *  right of its center for the SHOOTER to point straight at it. */
    public static double CAMERA_LEFT_OF_SHOOTER_IN = 5.5;
    /** Distance used for that correction when there's no 3D range. */
    public static double TYPICAL_SHOT_RANGE_IN = 60.0;

    // ---- Lock-on (power per degree of error) ----
    public static double kP = 0.025;
    public static double kD = 0.0015;
    public static double kS = 0.06;            // min power to get the servo moving
    /** Stop pushing once within this many degrees... */
    public static double DEADBAND_DEG = 1.0;   // was 0.6: smaller than camera noise -> constant twitching
    /** ...and stay stopped until the error grows past this (stops the kS kick from hunting). */
    public static double RELOCK_DEG = 2.0;
    public static double MAX_TRACK_POWER = 1.0;
    public static double ON_TARGET_DEG = 2.0;
    /** Must be on target this many loops in a row before "ready" (filters blur flicker). */
    public static int ON_TARGET_LOOPS = 2;

    /** Counter-rotation: turret power per deg/s of robot spin (IMU). Tune: spin the robot
     *  while locked and raise until the turret stops lagging. Roughly 1 / (turret deg/s at
     *  full power). Flip sign if it makes it worse. */
    public static double ROBOT_SPIN_FF = 0.0;

    // ---- Shoot while moving (needs encoder + Pedro) ----
    public static boolean LEAD_ENABLED = true;
    /** Ball's horizontal speed leaving the launcher, in/s. Tune with real shots. */
    public static double BALL_SPEED_IN_PER_SEC = 300;
    public static double MAX_LEAD_DEG = 20;

    // ---- Lost target ----
    /** Tags lost for less than this: keep aiming where the hive was (one blurry frame changes nothing). */
    public static double COAST_SEC = 0.5;
    /** Without encoder: after COAST, just stop for this long before searching. */
    public static double HOLD_SEC = 1.0;
    public static boolean SEARCH_ENABLED = true;
    public static double SEARCH_POWER = 0.25;
    public static double SEARCH_SWEEP_SEC = 1.5;

    // ---- Encoder (Axon analog feedback wire) ----
    /** Servo turns per ONE turret turn (gear ratio). 1.0 if direct drive. */
    public static double SERVO_TURNS_PER_TURRET_TURN = 1.0;
    /** Flip so the angle goes UP when the turret turns LEFT (counter-clockwise from above). */
    public static double ENCODER_DIRECTION = 1.0;
    /** Soft limits (deg from straight forward). +-200 reaches every direction with a 40 deg
     *  overlap, so it doesn't flip back and forth right at the limit. Set these to what your
     *  wires can actually take. Use huge numbers only if you add a slip ring. */
    public static double MIN_ANGLE_DEG = -200, MAX_ANGLE_DEG = 200;

    // ---- Wire protection WITHOUT the encoder (backup only) ----
    /** Turret speed at full power, deg/s. Measure it (time one full turn at power 1).
     *  Set it a bit HIGH on purpose: the estimate then hits the limits early = safer. */
    public static double EST_DEG_PER_SEC_AT_FULL = 400;
    /** Tighter limits for the estimate, since it drifts. */
    public static double EST_MIN_ANGLE_DEG = -160, EST_MAX_ANGLE_DEG = 160;

    private final CRServo servo;
    private final AnalogInput encoder;   // null if not plugged in / not configured
    private State state = State.OFF;
    private boolean trackingEnabled = true;

    private final ElapsedTime lostTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sweepTimer = new ElapsedTime();
    private double lastError = 0;
    private double error = 0;
    private double power = 0;
    private int onTargetCount = 0;
    private boolean settled = false;        // inside the deadband: stay still until RELOCK_DEG
    private boolean skipDerivative = true;  // aim point just jumped (new picture): no D kick
    private boolean haveBearing = false;
    private double aimTargetDeg = 0;        // turret angle we're steering to (for telemetry)

    // Short history of turret angle + robot heading, to look up "where were we when the
    // picture was taken" (the picture is 20-60 ms old when it arrives).
    private static final int HIST = 64;
    private final long[] histT = new long[HIST];
    private final double[] histAngle = new double[HIST], histHeading = new double[HIST];
    private int histN = 0, histI = 0;
    private double lastSeenSide = 1, searchDir = 1, searchLegSec = 0;
    private double leadDeg = 0;

    // angle tracking: real (encoder) or estimated (power x time) if no encoder
    private double lastRawDeg = Double.NaN, servoTotalDeg = 0, angleDeg = 0, rawVolts = 0;
    private boolean atWireLimit = false;
    private boolean unwinding = false;
    /** Give up an unwind after this long without seeing the tags. */
    public static double UNWIND_MAX_SEC = 3.0;

    // memory of where the hive was
    private double seenBearingRobotDeg = 0;  // hive direction relative to robot when last seen
    private double seenHeadingDeg = 0;       // robot IMU heading at that moment
    private boolean hiveFieldKnown = false;
    private double hiveFieldX = 0, hiveFieldY = 0;

    public Turret(HardwareMap hardwareMap, String servoName) {
        servo = hardwareMap.get(CRServo.class, servoName);
        servo.setPower(0);
        AnalogInput enc;
        try {
            enc = hardwareMap.get(AnalogInput.class, "turretEncoder");
        } catch (Exception e) {
            enc = null;
        }
        encoder = enc;
        // Start every match with the turret facing straight forward: that's angle 0.
    }

    public boolean hasEncoder() { return encoder != null; }
    public void setTrackingEnabled(boolean enabled) { trackingEnabled = enabled; }
    public boolean isTrackingEnabled() { return trackingEnabled; }

    /**
     * Call once per loop, after tracker.update() and motion.update().
     * @param manualPower driver override (-1..1), 0 when not used
     */
    public void update(HiveTracker tracker, RobotMotion motion, double manualPower) {
        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();
        readAngle();

        // +power turns right; robot spinning left (CCW, +rate) needs the turret to turn right
        double spinFF = TRACK_DIRECTION * ROBOT_SPIN_FF * motion.getYawRateDegPerSec();
        leadDeg = computeLeadDeg(motion);

        if (manualPower != 0) {
            state = State.MANUAL;
            power = manualPower;
            resetPd();
        } else if (!trackingEnabled) {
            state = State.OFF;
            power = 0;
            resetPd();
        } else if (tracker.hasTarget() || (haveBearing && lostTimer.seconds() < COAST_SEC)
                || (unwinding && lostTimer.seconds() < UNWIND_MAX_SEC)) {
            if (tracker.hasTarget() && tracker.isNewFrame()) {
                // NEW picture: work out where the hive is, using where the turret and robot were
                // pointing WHEN THE PICTURE WAS TAKEN (not now: we've moved since).
                double tx = tracker.getAimTx() - cameraOffsetDeg(tracker.getTargetRangeIn());
                double ageMs = tracker.getFrameAgeMs();
                seenBearingRobotDeg = historyAngle(ageMs) - tx;   // hive direction, robot frame
                seenHeadingDeg = historyHeading(ageMs, motion.getHeadingDeg());
                haveBearing = true;
                skipDerivative = true;
                if (Math.abs(tx) > 0.5) lastSeenSide = Math.signum(tx);
                if (hasEncoder()) rememberHiveOnField(tracker, motion);
            }
            if (tracker.hasTarget()) lostTimer.reset();
            // Steer to that direction every loop with our OWN angle (fresh every loop).
            // Robot turned since the picture -> the hive moved the other way in the robot frame.
            double predicted = seenBearingRobotDeg - (motion.getHeadingDeg() - seenHeadingDeg);
            State s = tracker.hasTarget() ? State.LOCKED : State.COAST;
            // near a wire limit angleErrorTo picks the long way around instead
            double e = angleErrorTo(predicted + leadDeg);
            enter(s, e);
            error = e;
            aimTargetDeg = angleDeg - e;
            if (s == State.LOCKED && Math.abs(error) > 90) unwinding = true;  // long way round
            if (Math.abs(error) < 20) unwinding = false;
            power = pd(error, dt) + spinFF;
        } else if (hasEncoder() && motion.hasOdometry() && hiveFieldKnown) {
            double bearingField = Math.toDegrees(Math.atan2(hiveFieldY - motion.getY(), hiveFieldX - motion.getX()));
            double bearingRobot = bearingField - Math.toDegrees(motion.getFieldHeadingRad());
            enter(State.ODOMETRY, angleErrorTo(bearingRobot + leadDeg));
            error = angleErrorTo(bearingRobot + leadDeg);
            power = pd(error, dt) + spinFF;
        } else if (!hasEncoder() && (lostTimer.seconds() < COAST_SEC + HOLD_SEC || !SEARCH_ENABLED)) {
            state = State.HOLD;
            power = spinFF;
            resetPd();
        } else if (!SEARCH_ENABLED) {
            state = State.HOLD;
            power = spinFF;
            resetPd();
        } else {
            search();
        }

        power = Range.clip(power, -1, 1);
        // Never drive past the wire limits (manual is allowed so you can unwind by hand)
        boolean turningLeft = TRACK_DIRECTION * power < 0;
        atWireLimit = (turningLeft && angleDeg >= maxAngle()) || (!turningLeft && angleDeg <= minAngle());
        if (atWireLimit && state != State.MANUAL) power = 0;
        servo.setPower(power);

        if (!hasEncoder()) {
            // estimate: +power (x TRACK_DIRECTION) turns right = angle goes down
            if (Math.abs(power) > 0.03) angleDeg -= TRACK_DIRECTION * power * EST_DEG_PER_SEC_AT_FULL * dt;
        }

        boolean onTarget = state == State.LOCKED && Math.abs(error) < ON_TARGET_DEG;
        onTargetCount = onTarget ? onTargetCount + 1 : 0;

        // remember where we pointed this loop (for the next picture's "where were we")
        histT[histI] = System.nanoTime();
        histAngle[histI] = angleDeg;
        histHeading[histI] = motion.getHeadingDeg();
        histI = (histI + 1) % HIST;
        histN = Math.min(histN + 1, HIST);
    }

    /** Turret angle when a picture that is ageMs old was taken (for the AprilTag position fix). */
    public double getAngleDegAt(double ageMs) { return historyAngle(ageMs); }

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

    // ---------------------------------------------------------------

    private void enter(State s, double err) {
        if (state != s) skipDerivative = true; // no derivative kick when switching modes
        state = s;
    }

    private void resetPd() { lastError = 0; error = 0; skipDerivative = true; settled = false; }

    /** Positive error = target is to the RIGHT of where we point. */
    private double pd(double err, double dt) {
        double derivative = skipDerivative ? 0 : (err - lastError) / dt;
        skipDerivative = false;
        lastError = err;
        // Deadband with hysteresis: once inside DEADBAND_DEG, stay still until RELOCK_DEG.
        double a = Math.abs(err);
        if (a <= DEADBAND_DEG) settled = true;
        else if (a > RELOCK_DEG) settled = false;
        if (settled) return 0;
        double out = kP * err + kD * derivative + kS * Math.signum(err);
        return TRACK_DIRECTION * Range.clip(out, -MAX_TRACK_POWER, MAX_TRACK_POWER);
    }

    /**
     * Error (deg, + = turn right) to reach a desired turret angle, picking the equivalent
     * angle (+-360) that stays inside the soft limits and is closest to where we are.
     * This is what unwinds the wires instead of going past a limit.
     */
    private double angleErrorTo(double desiredDeg) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double cand = desiredDeg + 360 * k;
            if (cand < minAngle() || cand > maxAngle()) continue;
            if (Double.isNaN(best) || Math.abs(cand - angleDeg) < Math.abs(best - angleDeg)) best = cand;
        }
        if (Double.isNaN(best)) best = Range.clip(desiredDeg, minAngle(), maxAngle());
        return angleDeg - best;
    }

    /** Angle the target appears right of camera center when the shooter is aimed at it. */
    private double cameraOffsetDeg(double rangeIn) {
        if (CAMERA_LEFT_OF_SHOOTER_IN == 0) return 0;
        double r = (Double.isNaN(rangeIn) || rangeIn < 12) ? TYPICAL_SHOT_RANGE_IN : rangeIn;
        return Math.toDegrees(Math.atan2(CAMERA_LEFT_OF_SHOOTER_IN, r));
    }

    /** Aim this far LEFT (+) of the hive to cancel the robot's sideways motion. */
    private double computeLeadDeg(RobotMotion motion) {
        if (!LEAD_ENABLED || !hasEncoder() || !motion.hasOdometry()) return 0;
        double a = Math.toRadians(angleDeg);              // turret direction in robot frame
        double vx = motion.getRobotVxForward(), vy = motion.getRobotVyLeft();
        double vRight = vx * Math.sin(a) - vy * Math.cos(a); // robot speed to the camera's right
        double lead = Math.toDegrees(Math.asin(Range.clip(vRight / BALL_SPEED_IN_PER_SEC, -1, 1)));
        return Range.clip(lead, -MAX_LEAD_DEG, MAX_LEAD_DEG);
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

    private void search() {
        if (state != State.SEARCH) {
            searchDir = lastSeenSide;
            searchLegSec = SEARCH_SWEEP_SEC;
            sweepTimer.reset();
        } else {
            boolean atLimit = angleDeg >= maxAngle() - 5 || angleDeg <= minAngle() + 5;
            if (sweepTimer.seconds() > searchLegSec || atLimit) {
                searchDir = -searchDir;
                searchLegSec = 2 * SEARCH_SWEEP_SEC;
                sweepTimer.reset();
            }
        }
        state = State.SEARCH;
        resetPd();
        power = TRACK_DIRECTION * searchDir * SEARCH_POWER;
    }

    private double minAngle() { return hasEncoder() ? MIN_ANGLE_DEG : EST_MIN_ANGLE_DEG; }
    private double maxAngle() { return hasEncoder() ? MAX_ANGLE_DEG : EST_MAX_ANGLE_DEG; }

    /**
     * Teleop after an auto: the turret is NOT facing forward, it's wherever the auto left it.
     * Start counting from that angle so wire limits and aiming stay right.
     */
    public void startFrom(double turretDeg) {
        servoTotalDeg = turretDeg * SERVO_TURNS_PER_TURRET_TURN / ENCODER_DIRECTION;
        angleDeg = turretDeg;
        unwinding = false;
    }

    /** Call with the turret pointing straight forward: sets that as angle 0. */
    public void rezero() {
        servoTotalDeg = 0;
        angleDeg = 0;
        unwinding = false;
    }

    private void readAngle() {
        if (encoder == null) return;
        rawVolts = encoder.getVoltage();
        double raw = rawVolts / encoder.getMaxVoltage() * 360.0;
        if (!Double.isNaN(lastRawDeg)) {
            double d = raw - lastRawDeg;
            if (d > 180) d -= 360;
            if (d < -180) d += 360;
            servoTotalDeg += d;
        }
        lastRawDeg = raw;
        angleDeg = ENCODER_DIRECTION * servoTotalDeg / SERVO_TURNS_PER_TURRET_TURN;
    }

    // ---------------------------------------------------------------

    public State getState() { return state; }

    /** Centered on the target for ON_TARGET_LOOPS loops in a row. */
    public boolean isSteadyOnTarget() { return onTargetCount >= ON_TARGET_LOOPS; }

    public double getLeadDeg() { return leadDeg; }

    /** Aiming error right now, degrees (+ = target is to the right). */
    public double getErrorDeg() { return error; }

    /** Robot speed TOWARD the hive along the turret's aim, in/s (+ = closing in). 0 without Pedro. */
    public double getSpeedTowardTarget(RobotMotion motion) {
        if (!motion.hasOdometry()) return 0;
        double a = Math.toRadians(angleDeg);
        return motion.getRobotVxForward() * Math.cos(a) + motion.getRobotVyLeft() * Math.sin(a);
    }

    /**
     * Autos: tell the turret where the hive is on the field (from the field map) so it can aim
     * by odometry before the camera ever sees the tags. Camera sightings keep refining it.
     */
    public void setHiveFieldPosition(double x, double y) {
        hiveFieldX = x;
        hiveFieldY = y;
        hiveFieldKnown = true;
    }

    /** Current turret angle, degrees (0 = straight forward). */
    public double getAngleDeg() { return angleDeg; }

    /** Distance to the remembered hive position from odometry, inches (NaN if unknown). */
    public double getOdometryDistance(RobotMotion motion) {
        if (!hiveFieldKnown || !motion.hasOdometry()) return Double.NaN;
        return Math.hypot(hiveFieldX - motion.getX(), hiveFieldY - motion.getY());
    }

    public void stop() {
        power = 0;
        servo.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret", "%s  power %.2f  err %.1f  lead %.1f deg%s", state, power, error, leadDeg,
                settled ? "  (settled)" : "");
        telemetry.addData("Turret aim", "steering to %.1f deg, now %.1f deg", aimTargetDeg, angleDeg);
        telemetry.addData("Turret angle", hasEncoder()
                ? String.format("%.1f deg  (encoder %.3f V)", angleDeg, rawVolts)
                : String.format("~%.0f deg ESTIMATED (no encoder)", angleDeg));
        if (atWireLimit) telemetry.addLine("!! WIRE LIMIT: turret stopped. Unwind with dpad, face forward, press A to re-zero");
        if (hiveFieldKnown) telemetry.addData("Hive remembered at", "%.1f, %.1f", hiveFieldX, hiveFieldY);
    }
}
