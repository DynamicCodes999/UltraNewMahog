package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker;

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
    public static double TRACK_DIRECTION = 1.0;

    // ---- Lock-on (power per degree of error) ----
    public static double kP = 0.025;
    public static double kD = 0.0015;
    public static double kS = 0.06;            // min power to get the servo moving
    public static double DEADBAND_DEG = 0.6;
    public static double MAX_TRACK_POWER = 1.0;
    public static double ON_TARGET_DEG = 1.5;
    /** Must be on target this many loops in a row before "ready" (filters blur flicker). */
    public static int ON_TARGET_LOOPS = 3;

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
    public static double COAST_SEC = 0.6;      // with encoder
    public static double HOLD_SEC = 0.75;      // without encoder
    public static boolean SEARCH_ENABLED = true;
    public static double SEARCH_POWER = 0.25;
    public static double SEARCH_SWEEP_SEC = 1.5;

    // ---- Encoder (Axon analog feedback wire) ----
    /** Servo turns per ONE turret turn (gear ratio). 1.0 if direct drive. */
    public static double SERVO_TURNS_PER_TURRET_TURN = 1.0;
    /** Flip so the angle goes UP when the turret turns LEFT (counter-clockwise from above). */
    public static double ENCODER_DIRECTION = 1.0;
    /** Soft limits (deg from straight forward). +-200 lets it reach any direction with
     *  wire slack. Use huge numbers if you add a slip ring. */
    public static double MIN_ANGLE_DEG = -200, MAX_ANGLE_DEG = 200;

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
    private double lastSeenSide = 1, searchDir = 1, searchLegSec = 0;
    private double leadDeg = 0;

    // encoder angle tracking
    private double lastRawDeg = Double.NaN, servoTotalDeg = 0, angleDeg = 0;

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
        } else if (tracker.hasTarget()) {
            double tx = tracker.getAimTx();
            enter(State.LOCKED, tx - leadDeg);
            lostTimer.reset();
            if (Math.abs(tx) > 0.5) lastSeenSide = Math.signum(tx);

            if (hasEncoder()) {
                seenBearingRobotDeg = angleDeg - tx;   // where the hive is, relative to robot
                seenHeadingDeg = motion.getHeadingDeg();
                rememberHiveOnField(tracker, motion);
                error = angleErrorTo(seenBearingRobotDeg + leadDeg);
            } else {
                error = tx - leadDeg;
            }
            power = pd(error, dt) + spinFF;
        } else if (hasEncoder() && lostTimer.seconds() < COAST_SEC) {
            // Robot turned by dHeading since we last saw it -> hive moved the other way
            double predicted = seenBearingRobotDeg - (motion.getHeadingDeg() - seenHeadingDeg);
            enter(State.COAST, angleErrorTo(predicted + leadDeg));
            error = angleErrorTo(predicted + leadDeg);
            power = pd(error, dt) + spinFF;
        } else if (hasEncoder() && motion.hasOdometry() && hiveFieldKnown) {
            double bearingField = Math.toDegrees(Math.atan2(hiveFieldY - motion.getY(), hiveFieldX - motion.getX()));
            double bearingRobot = bearingField - Math.toDegrees(motion.getFieldHeadingRad());
            enter(State.ODOMETRY, angleErrorTo(bearingRobot + leadDeg));
            error = angleErrorTo(bearingRobot + leadDeg);
            power = pd(error, dt) + spinFF;
        } else if (!hasEncoder() && (lostTimer.seconds() < HOLD_SEC || !SEARCH_ENABLED)) {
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
        // Never drive past the soft limits (only possible with the encoder)
        if (hasEncoder() && state != State.MANUAL) {
            boolean turningLeft = TRACK_DIRECTION * power < 0;
            if ((turningLeft && angleDeg >= MAX_ANGLE_DEG) || (!turningLeft && angleDeg <= MIN_ANGLE_DEG)) {
                power = 0;
            }
        }
        servo.setPower(power);

        boolean onTarget = state == State.LOCKED && Math.abs(error) < ON_TARGET_DEG;
        onTargetCount = onTarget ? onTargetCount + 1 : 0;
    }

    // ---------------------------------------------------------------

    private void enter(State s, double err) {
        if (state != s) lastError = err; // no derivative kick when switching modes
        state = s;
    }

    private void resetPd() { lastError = 0; error = 0; }

    /** Positive error = target is to the RIGHT of where we point. */
    private double pd(double err, double dt) {
        double derivative = (err - lastError) / dt;
        lastError = err;
        if (Math.abs(err) <= DEADBAND_DEG) return 0;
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
            if (cand < MIN_ANGLE_DEG || cand > MAX_ANGLE_DEG) continue;
            if (Double.isNaN(best) || Math.abs(cand - angleDeg) < Math.abs(best - angleDeg)) best = cand;
        }
        if (Double.isNaN(best)) best = Range.clip(desiredDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        return angleDeg - best;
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
            boolean atLimit = hasEncoder() && (angleDeg >= MAX_ANGLE_DEG - 5 || angleDeg <= MIN_ANGLE_DEG + 5);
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

    private void readAngle() {
        if (encoder == null) return;
        double raw = encoder.getVoltage() / encoder.getMaxVoltage() * 360.0;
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

    public void stop() {
        power = 0;
        servo.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret", "%s  power %.2f  err %.1f  lead %.1f deg", state, power, error, leadDeg);
        telemetry.addData("Turret angle", hasEncoder() ? String.format("%.1f deg", angleDeg) : "no encoder (basic mode)");
        if (hiveFieldKnown) telemetry.addData("Hive remembered at", "%.1f, %.1f", hiveFieldX, hiveFieldY);
    }
}
