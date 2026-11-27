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
 * Turret on an Axon servo in continuous mode, aimed by the Limelight that rides on it. The camera
 * turns with the turret, so a tag's tx is the aiming error.
 *
 * With just the Limelight and the Control Hub IMU, it locks on tx and turns against the robot
 * when the robot spins. With the Axon encoder wire on analog port "turretEncoder" and Pedro
 * tuned, it also:
 *   - knows its angle, so it keeps to the wire limits,
 *   - keeps aiming through short camera dropouts (COAST),
 *   - aims at the remembered hive position anywhere on the field with no tags (ODOMETRY),
 *   - aims ahead while driving to cancel the robot's sideways speed (lead).
 *
 * How it aims without hunting back and forth: the camera sends 20 to 90 frames a second, and each
 * is already 20 to 60 ms old. So on each new frame it works out
 *     hive direction = turret angle when the frame was taken - tx
 * and between frames it steers to that direction with its own angle (encoder, or an estimate
 * from power and time), which updates every loop. Robot turning is taken out with the IMU.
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

    /** Flip this if the turret turns away from the tags. Positive power should turn it right. */
    public static double TRACK_DIRECTION = -1.0; // +1 turned away from the tags on the robot

    /** How far the Limelight sits left of the shooter's center line, inches (negative if right).
     *  Measure it. The camera then has to see the target a little right of center for the
     *  shooter to point straight at it. */
    public static double CAMERA_LEFT_OF_SHOOTER_IN = 4.625;
    /** Distance used for that correction when there's no 3D range. */
    public static double TYPICAL_SHOT_RANGE_IN = 60.0;

    // ---- Lock-on (power per degree of error) ----
    public static double kP = 0.025;
    public static double kD = 0.0015;
    public static double kS = 0.06;            // min power to get the servo moving
    /** Stop pushing once within this many degrees... */
    public static double DEADBAND_DEG = 1.0;   // 0.6 was smaller than the camera noise and twitched
    /** ...and stay stopped until the error grows past this (stops the kS kick from hunting). */
    public static double RELOCK_DEG = 2.0;
    public static double MAX_TRACK_POWER = 1.0;
    public static double ON_TARGET_DEG = 2.0;
    /** On target this many loops in a row before it's ready (filters out blur flicker). */
    public static int ON_TARGET_LOOPS = 2;

    /** Turret power per deg/s of robot spin, to turn against it. To tune, spin the robot while
     *  locked and raise it until the turret stops lagging. It's about 1 / (turret deg/s at full
     *  power). Flip the sign if it makes things worse. */
    public static double ROBOT_SPIN_FF = 0.0015;

    // ---- Shoot while moving (needs encoder + Pedro) ----
    public static boolean LEAD_ENABLED = true;
    /** Ball's horizontal speed leaving the launcher, in/s. Tune with real shots. */
    public static double BALL_SPEED_IN_PER_SEC = 300;
    public static double MAX_LEAD_DEG = 20;

    // ---- Lost target ----
    /** If the tags are gone for less than this, keep aiming where the hive was. */
    public static double COAST_SEC = 0.5;
    /** Without the encoder, stop this long after losing the tags before searching. */
    public static double HOLD_SEC = 1.0;
    public static boolean SEARCH_ENABLED = true;
    public static double SEARCH_POWER = 0.25;
    public static double SEARCH_SWEEP_SEC = 1.5;

    // ---- Encoder (Axon analog feedback wire) ----
    /** Servo turns per turret turn (gear ratio). 1.0 for direct drive. */
    public static double SERVO_TURNS_PER_TURRET_TURN = 1.0;
    /** Flip so the angle goes up when the turret turns left (counter-clockwise from above). */
    public static double ENCODER_DIRECTION = 1.0;
    /** Wire limits in degrees from straight forward (+ is left). Small for now: the cables
     *  came unplugged at about 180. Left has more room than right. Only go big with a slip ring. */
    public static double MIN_ANGLE_DEG = -25, MAX_ANGLE_DEG = 45;
    /**
     * Safety: the turret checks that its encoder counts the same way it's pushed. If not, it flips
     * the encoder once for this OpMode (and says so on the screen). If it's still wrong, or it ever
     * ends up PAST_LIMIT_STOP_DEG past a limit, it turns itself off until the OpMode restarts.
     */
    public static double PAST_LIMIT_STOP_DEG = 10;

    // ---- Wire protection without the encoder (backup only) ----
    /** Turret speed at full power, deg/s. Time one full turn at power 1. Setting it a little high
     *  makes the estimate reach the limits early, which is safer. */
    public static double EST_DEG_PER_SEC_AT_FULL = 400;
    /** Tighter limits for the estimate, since it drifts. */
    public static double EST_MIN_ANGLE_DEG = -25, EST_MAX_ANGLE_DEG = 45;

    private final CRServo servo;
    private final AnalogInput encoder;   // null if it's not in the config
    private State state = State.OFF;
    private boolean trackingEnabled = true;

    private final ElapsedTime lostTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sweepTimer = new ElapsedTime();
    private double lastError = 0;
    private double error = 0;
    private double power = 0;
    private int onTargetCount = 0;
    private boolean settled = false;        // inside the deadband, so stay still until RELOCK_DEG
    private boolean skipDerivative = true;  // the aim point just jumped on a new frame, so skip D
    private boolean haveBearing = false;
    private double aimTargetDeg = 0;        // turret angle we're steering to (for telemetry)

    // Recent turret angles and robot headings, to look up where things were pointing when a frame
    // was taken (frames are 20 to 60 ms old when they arrive).
    private static final int HIST = 64;
    private final long[] histT = new long[HIST];
    private final double[] histAngle = new double[HIST], histHeading = new double[HIST];
    private int histN = 0, histI = 0;
    private double lastSeenSide = 1, searchDir = 1, searchLegSec = 0;
    private double leadDeg = 0;

    // Turret angle, from the encoder or estimated from power and time
    private double lastRawDeg = Double.NaN, servoTotalDeg = 0, angleDeg = 0, rawVolts = 0;
    private boolean atWireLimit = false;
    private boolean unwinding = false;
    /** Give up an unwind after this long without seeing the tags. */
    public static double UNWIND_MAX_SEC = 3.0;

    // Where the hive was last seen
    private double seenBearingRobotDeg = 0;  // hive direction relative to robot when last seen
    private double seenHeadingDeg = 0;       // robot heading at that moment
    /** Smoothed direction to the hive: turret angle plus robot heading, so it holds still while turning. */
    private double worldBearingDeg = 0;
    private int bearingJumps = 0;
    private HiveTracker.Cell bearingCell = null;
    /** How much of the old direction to keep each frame (0 = use only the newest frame). */
    public static double BEARING_SMOOTHING = 0.3;
    /** A frame this far from the smoothed direction is skipped once (a glitch), then accepted. */
    public static double BEARING_JUMP_DEG = 10;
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
        // Every match starts with the turret facing straight forward, which is angle 0.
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
                // New frame: work out where the hive is from where the turret and robot were
                // pointing when the frame was taken, not now, since they've moved since.
                // Turn this frame's raw angle into a direction to the hive that doesn't change when
                // the robot or turret moves (turret angle + robot heading at the moment the frame
                // was taken), then smooth that. Smoothing the camera angle itself would mix frames
                // taken from different turret angles, which lags and swings while turning.
                double tx = tracker.getRawTx() - cameraOffsetDeg(tracker.getTargetRangeIn());
                double ageMs = tracker.getFrameAgeMs();
                double headingThen = historyHeading(ageMs, motion.getHeadingDeg());
                double world = historyAngle(ageMs) - tx + headingThen;
                boolean newCell = tracker.getTargetCell() != bearingCell;
                bearingCell = tracker.getTargetCell();
                double diff = world - worldBearingDeg;
                if (!haveBearing || newCell) {
                    worldBearingDeg = world;
                    bearingJumps = 0;
                } else if (Math.abs(diff) > BEARING_JUMP_DEG && bearingJumps < 1) {
                    bearingJumps++;                       // one odd frame: skip it
                } else {
                    worldBearingDeg = Math.abs(diff) > BEARING_JUMP_DEG ? world
                            : worldBearingDeg + (1 - BEARING_SMOOTHING) * diff;
                    bearingJumps = 0;
                }
                seenHeadingDeg = headingThen;
                seenBearingRobotDeg = worldBearingDeg - headingThen;   // hive direction, robot frame
                haveBearing = true;
                skipDerivative = true;
                if (Math.abs(tx) > 0.5) lastSeenSide = Math.signum(tx);
                if (hasEncoder()) rememberHiveOnField(tracker, motion);
            }
            if (tracker.hasTarget()) lostTimer.reset();
            // Steer to that direction every loop using the turret's own angle. If the robot turned
            // since the frame, the hive moved the other way relative to the robot.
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
        // Never drive past the wire limits. Manual can, so you can unwind by hand.
        boolean turningLeft = TRACK_DIRECTION * power < 0;
        atWireLimit = (turningLeft && angleDeg >= maxAngle()) || (!turningLeft && angleDeg <= minAngle());
        if (atWireLimit && state != State.MANUAL) power = 0;
        checkSafety();
        if (safetyStop != null && state != State.MANUAL) { power = 0; state = State.OFF; }
        servo.setPower(power);

        if (!hasEncoder()) {
            // estimate: +power (x TRACK_DIRECTION) turns right = angle goes down
            if (Math.abs(power) > 0.03) angleDeg -= TRACK_DIRECTION * power * EST_DEG_PER_SEC_AT_FULL * dt;
        }

        boolean onTarget = state == State.LOCKED && Math.abs(error) < ON_TARGET_DEG;
        onTargetCount = onTarget ? onTargetCount + 1 : 0;

        // Save where it pointed this loop, for looking up the next frame.
        histT[histI] = System.nanoTime();
        histAngle[histI] = angleDeg;
        histHeading[histI] = motion.getHeadingDeg();
        histI = (histI + 1) % HIST;
        histN = Math.min(histN + 1, HIST);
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

    // ---------------------------------------------------------------

    private void enter(State s, double err) {
        if (state != s) skipDerivative = true; // no derivative kick when switching modes
        state = s;
    }

    private void resetPd() { lastError = 0; error = 0; skipDerivative = true; settled = false; }

    /** A positive error means the target is right of where the turret points. */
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

    /** Aim this far left (+) of the hive to cancel the robot's sideways motion. */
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

    private double minAngle() {
        double m = hasEncoder() ? MIN_ANGLE_DEG : EST_MIN_ANGLE_DEG;
        return Double.isNaN(rightLimitDeg) ? m : Math.max(m, -rightLimitDeg);
    }
    private double maxAngle() {
        double m = hasEncoder() ? MAX_ANGLE_DEG : EST_MAX_ANGLE_DEG;
        return Double.isNaN(leftLimitDeg) ? m : Math.min(m, leftLimitDeg);
    }

    private double leftLimitDeg = Double.NaN, rightLimitDeg = Double.NaN;

    // ---- safety stop ----
    private String safetyStop = null;

    /** Why the turret turned itself off, or null if it's fine. */
    public String safetyStop() { return safetyStop; }

    /**
     * Watches the encoder against the push. Pushing left should make the angle go up. If it goes
     * the other way, or the turret ends up well past a limit, stop for good (this OpMode).
     */
    private void checkSafety() {
        if (safetyStop != null || !hasEncoder() || state == State.MANUAL) { lastExpected = 0; prevCheckAngle = Double.NaN; return; }
        if (angleDeg > maxAngle() + PAST_LIMIT_STOP_DEG || angleDeg < minAngle() - PAST_LIMIT_STOP_DEG) {
            safetyStop = String.format(java.util.Locale.US,
                    "%.0f deg is past its limits (%.0f to %.0f). Check ENCODER_DIRECTION and the gear ratio.",
                    angleDeg, minAngle(), maxAngle());
            return;
        }
        // Direction check: add up how the angle moved against the way the turret was pushed.
        // Tracking pushes flip back and forth with every camera frame, so look at the total.
        if (!Double.isNaN(prevCheckAngle) && lastExpected != 0) {
            double d = angleDeg - prevCheckAngle;
            agree += d * lastExpected;
            moveTotal += Math.abs(d);
            if (moveTotal > DIRECTION_CHECK_DEG) {
                if (agree < -0.5 * moveTotal) {
                    if (encoderFlips == 0) {
                        flipEncoder();
                    } else {
                        safetyStop = "it still moves the opposite way from the push after flipping the encoder. "
                                + "Check TRACK_DIRECTION and the turretEncoder wiring.";
                    }
                } else if (agree > 0.5 * moveTotal) {
                    directionOk = true;
                }
                agree = 0;
                moveTotal = 0;
            }
        }
        prevCheckAngle = angleDeg;
        lastExpected = Math.abs(power) >= 0.12 ? -Math.signum(TRACK_DIRECTION * power) : 0;   // +1 = angle should go up (left)
    }

    // ---- encoder direction check ----
    /** Degrees of turret movement looked at before deciding whether the encoder counts the right way. */
    public static double DIRECTION_CHECK_DEG = 25;
    private double encoderSign = 1;
    private int encoderFlips = 0;
    private boolean directionOk = false;
    private double prevCheckAngle = Double.NaN, lastExpected = 0, agree = 0, moveTotal = 0;
    private String encoderNote = null;

    /** The encoder counted backwards: flip it for the rest of this OpMode and say so. */
    private void flipEncoder() {
        encoderSign = -encoderSign;
        encoderFlips++;
        angleDeg = -angleDeg;
        prevCheckAngle = angleDeg;
        histN = 0;              // old angles were counted the wrong way
        haveBearing = false;
        unwinding = false;
        resetPd();
        encoderNote = String.format(java.util.Locale.US,
                "The turret encoder counted backwards, so it was flipped for now. Set ENCODER_DIRECTION = %.1f in Turret.java.",
                ENCODER_DIRECTION * encoderSign);
    }

    /** Set when the encoder direction had to be fixed on the fly (show it on the screen), else null. */
    public String encoderNote() { return encoderNote; }

    /** "checking", "right" or "flipped", for telemetry. */
    public String encoderDirection() {
        if (!hasEncoder()) return "no encoder";
        if (encoderFlips > 0) return "was backwards, flipped";
        return directionOk ? "right" : "checking (move the turret)";
    }

    /**
     * Keeps the turret within leftDeg to the left and rightDeg to the right of straight forward,
     * on top of the wire limits, for when the cables can't take much turning. Tracking, search and
     * odometry aiming all stop at these.
     */
    public void setRange(double leftDeg, double rightDeg) {
        leftLimitDeg = Math.abs(leftDeg);
        rightLimitDeg = Math.abs(rightDeg);
    }

    /** True when the turret is held at one end of its range (the target is past it). */
    public boolean atRangeLimit() { return atWireLimit; }

    /**
     * For teleop after an auto, when the turret is wherever the auto left it instead of forward.
     * Counting starts from that angle so the wire limits and aiming stay right.
     */
    public void startFrom(double turretDeg) {
        servoTotalDeg = turretDeg * SERVO_TURNS_PER_TURRET_TURN / (ENCODER_DIRECTION * encoderSign);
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
        angleDeg = ENCODER_DIRECTION * encoderSign * servoTotalDeg / SERVO_TURNS_PER_TURRET_TURN;
    }

    // ---------------------------------------------------------------

    public State getState() { return state; }

    /** Centered on the target for ON_TARGET_LOOPS loops in a row. */
    public boolean isSteadyOnTarget() { return onTargetCount >= ON_TARGET_LOOPS; }

    public double getLeadDeg() { return leadDeg; }

    /** Aiming error right now, degrees (+ = target is to the right). */
    public double getErrorDeg() { return error; }
    /** Power sent to the turret servo this loop (-1 to 1). */
    public double getPower() { return power; }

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
        if (safetyStop != null) telemetry.addLine("TURRET STOPPED FOR SAFETY: " + safetyStop);
        if (encoderNote != null) telemetry.addLine(encoderNote);
        if (atWireLimit) telemetry.addLine("TURRET AT THE WIRE LIMIT. Unwind with the dpad, face it forward, press A to zero.");
        telemetry.addData("Turret", "%s, %.1f deg off, power %.2f%s", state, error, power, settled ? ", settled" : "");
        telemetry.addData("Turret angle", hasEncoder()
                ? String.format(java.util.Locale.US, "%.1f deg, going to %.1f (encoder %.3f V)", angleDeg, aimTargetDeg, rawVolts)
                : String.format(java.util.Locale.US, "about %.0f deg, going to %.0f (no encoder, estimated)", angleDeg, aimTargetDeg));
        if (leadDeg != 0) telemetry.addData("Lead", "%.1f deg", leadDeg);
        if (hiveFieldKnown) telemetry.addData("Hive at", "x %.1f, y %.1f", hiveFieldX, hiveFieldY);
    }
}
