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
 *   OFF       tracking turned off: with the encoder it actively holds its angle on the robot
 *   MANUAL    driver override
 *   LOCKED    tags visible
 *   COAST     tags lost < COAST_SEC: aim where the hive should be (needs encoder)
 *   ODOMETRY  tags lost: aim at remembered hive position (needs encoder + Pedro)
 *   HOLD      tags lost: with the encoder it actively holds the direction the hive was last
 *             seen in (or where you let go of the dpad), turning against the robot as it turns,
 *             so driving can't knock it off. Without the encoder it only counters robot spin.
 *   SEARCH    lost longer: sweep back and forth toward where the tags were last seen
 *   FORWARD   tags lost, with setForwardWhenLost(true) (drive TeleOp): face straight forward and
 *             lock there on the robot. After a dpad move it first holds where you let go for
 *             MANUAL_GRACE_SEC, so the camera gets a chance to find the tags.
 */
public class Turret {

    public enum State { OFF, MANUAL, LOCKED, COAST, ODOMETRY, HOLD, SEARCH, FORWARD }

    /** Flip this if the turret turns away from the tags. Positive power should turn it right. */
    public static double TRACK_DIRECTION = -1.0; // +1 turned away from the tags on the robot

    /** How far the Limelight sits left of the shooter's center line, inches (negative if right).
     *  Measure it. The camera then has to see the target a little right of center for the
     *  shooter to point straight at it. */
    public static double CAMERA_LEFT_OF_SHOOTER_IN = 4.625;
    /** Distance used for that correction when there's no 3D range. */
    public static double TYPICAL_SHOT_RANGE_IN = 60.0;

    // ---- Encoder check from the camera (no extra movement) ----
    /**
     * While the turret aims, each new camera frame is compared with the encoder: when the turret
     * turns left, the hive slides right in the picture by about the same amount. If the two go
     * opposite ways, the encoder counts backwards and gets flipped. If the sizes differ, the gear
     * ratio is off and the angle is scaled to match the camera. Until LEARN_DEG of turret movement
     * has been seen, the turret aims with the camera only (gently), then it switches to the
     * faster encoder aim.
     */
    public static double LEARN_DEG = 15;
    /** Frames only count while the robot turns slower than this (deg/s). Was 120: fast turns
     *  in CycleAuto taught it a wrong scale and the turret went round about 180. */
    public static double LEARN_MAX_ROBOT_TURN = 30;
    /** ...and drives slower than this (in/s). Driving slides the hive across the picture, which
     *  looked like the encoder over-counting. */
    public static double LEARN_MAX_ROBOT_SPEED = 6;
    /** Let the camera change the encoder's scale. Off: the Axon reads the turret directly, so the
     *  scale is known, and a wrong learned scale let the turret run past its limits. */
    public static boolean LEARN_SCALE = false;
    /** Never scale the encoder further than this from 1 (if LEARN_SCALE is on). */
    public static double MAX_SCALE_CHANGE = 0.2;
    /** An encoder reading that jumps more than this in one loop is a glitch and is skipped. */
    public static double ENCODER_MAX_STEP_DEG = 90;

    // ---- Aim (camera-led, with encoder and Pinpoint help) ----
    /** Power per degree off, minimum push and top speed once the encoder is helping. */
    public static double AIM_KP = 0.02, AIM_KS = 0.05, AIM_MAX_POWER = 0.6;
    /** Camera-only (before the encoder is checked, or with no encoder): gentle, since pictures are 50-80 ms old. */
    public static double SIMPLE_KP = 0.008, SIMPLE_KS = 0.04, SIMPLE_MAX_POWER = 0.3;
    /** Stop once this close, and don't move again until this far off. */
    public static double AIM_DEADBAND_DEG = 1.5, AIM_RELOCK_DEG = 3.0;
    /** True: never use the encoder to help aim (camera only). */
    public static boolean SIMPLE_AIM = false;
    /**
     * Damping (the D in PID): power taken off per deg/s the turret is already turning toward the
     * hive, from the encoder. It brakes the turret as it closes in so it doesn't run past and swing
     * back. Only used once the camera has confirmed the encoder. Raise it if the turret still
     * overshoots, lower it if the turret gets slow or stalls short of the tags. 0 turns it off.
     */
    public static double AIM_KD = 0.001;
    /** Smoothing of the turret speed reading (0 to 1, lower is smoother but later). */
    public static double SPEED_FILTER = 0.4;

    // ---- Odometry aim when the camera has lost the hive (needs the encoder) ----
    public static double kP = 0.025;
    public static double kD = 0.0015;
    public static double kS = 0.06;            // min power to get the servo moving
    /** Stop pushing once within this many degrees... */
    public static double DEADBAND_DEG = 1.0;   // 0.6 was smaller than the camera noise and twitched
    /** ...and stay stopped until the error grows past this (stops the kS kick from hunting). */
    public static double RELOCK_DEG = 2.0;
    public static double MAX_TRACK_POWER = 0.6;
    public static double ON_TARGET_DEG = 2.0;
    /** On target this many loops in a row before it's ready (filters out blur flicker). */
    public static int ON_TARGET_LOOPS = 2;

    /** Turret power per deg/s of robot spin, to turn against it. To tune, spin the robot while
     *  locked and raise it until the turret stops lagging. It's about 1 / (turret deg/s at full
     *  power). Flip the sign if it makes things worse. */
    public static double ROBOT_SPIN_FF = 0.0012;   // was 0 (off). About half of 1 / (Axon ~500 deg/s at full power)

    // ---- Lock (hold) with the Axon encoder ----
    /** Hold strength when locked in place without tags (power per degree), minimum push, top speed.
     *  drivetest's hold used 0.02 / 0.05 / 0.9 and kept the turret still while driving. */
    public static double HOLD_KP = 0.02, HOLD_KS = 0.05, HOLD_MAX_POWER = 0.9;
    /** Stop pushing once this close to the hold angle, start again past HOLD_RELOCK_DEG. */
    public static double HOLD_DEADBAND_DEG = 1.0, HOLD_RELOCK_DEG = 2.0;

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
    /** With setForwardWhenLost: after a dpad move with no tags, hold there this long before facing forward. */
    public static double MANUAL_GRACE_SEC = 1.5;
    /** With setForwardWhenLost: after losing the tags, keep pointing at the hive this long before
     *  facing forward, so a tag blinking out at speed doesn't swing it forward and back. */
    public static double LOST_KEEP_AIM_SEC = 2.0;

    /** Predict how the hive moves in the picture as the robot drives (needs the Pinpoint). */
    public static boolean TRANSLATION_PREDICT = true;
    /** Closest range used for that prediction, so it doesn't blow up right under the hive. */
    public static double PREDICT_MIN_RANGE_IN = 24;
    public static boolean SEARCH_ENABLED = false;   // the sweep looked like oscillating; with a small range it holds still instead
    public static double SEARCH_POWER = 0.25;
    public static double SEARCH_SWEEP_SEC = 1.5;

    // ---- Encoder (Axon analog feedback wire) ----
    /** Servo turns per turret turn (gear ratio). 1.0 for direct drive. */
    public static double SERVO_TURNS_PER_TURRET_TURN = 1.0;
    /** Flip so the angle goes up when the turret turns left (counter-clockwise from above). */
    public static double ENCODER_DIRECTION = 1.0;
    /**
     * Turret limits in degrees from straight forward (+ is left, - is right). It never drives past
     * them, by hand or by itself. To take the limits off, set USE_LIMITS to false (watch the wires:
     * they came unplugged at about 180).
     */
    public static boolean USE_LIMITS = true;
    public static double MIN_ANGLE_DEG = -60, MAX_ANGLE_DEG = 60;   // was -90 / 90, before that -25 / 45
    /** Slow down when heading out and this close to a limit, so it stops on it instead of past it. */
    public static double LIMIT_SLOW_DEG = 20;
    /** Slowest it goes right at the limit. */
    public static double LIMIT_MIN_POWER = 0.1;
    /** Stop this early for each deg/s it's still turning (it coasts after the power goes to 0). */
    public static double LIMIT_COAST_SEC = 0.08;
    /** Past a limit: push back in at this power. */
    public static double LIMIT_PUSH_BACK_POWER = 0.25;
    /**
     * Safety: if the turret moves this many degrees the opposite way from the way it's being
     * pushed, the encoder and the servo disagree (ENCODER_DIRECTION or TRACK_DIRECTION is wrong).
     * Then the limits can't work, so the turret turns itself off until the OpMode restarts.
     */
    public static double WRONG_WAY_DEG = 10;
    /** ...after being pushed the same way at least this long (so coasting doesn't count). */
    public static double WRONG_WAY_MIN_PUSH_SEC = 0.3;
    /** Also off if it ever gets this far past a limit. */
    public static double PAST_LIMIT_STOP_DEG = 10;

    // ---- Wire protection without the encoder (backup only) ----
    /** Turret speed at full power, deg/s. Time one full turn at power 1. Setting it a little high
     *  makes the estimate reach the limits early, which is safer. */
    public static double EST_DEG_PER_SEC_AT_FULL = 400;
    /** Tighter limits for the estimate, since it drifts. */
    public static double EST_MIN_ANGLE_DEG = -55, EST_MAX_ANGLE_DEG = 55;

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
    private double transSinceFrameDeg = 0;   // how far the hive slid in the picture since the last frame, from driving

    // Turret angle, from the encoder or estimated from power and time
    private double lastRawDeg = Double.NaN, servoTotalDeg = 0, angleDeg = 0, rawVolts = 0;
    private double lastServoStepDeg = 0;   // servo turn since the last reading
    private double turretSpeedDps = 0;     // turret turn rate, deg/s, + = left (filtered)
    private boolean atWireLimit = false;
    private boolean unwinding = false;
    /** Give up an unwind after this long without seeing the tags. */
    public static double UNWIND_MAX_SEC = 3.0;

    // Where the hive was last seen
    private double seenBearingRobotDeg = 0;  // hive direction relative to robot when last seen
    private double frameTx = 0, frameAngle = 0, frameHeading = 0;   // the last camera picture
    private boolean haveFrame = false;
    private double seenHeadingDeg = 0;       // robot IMU heading at that moment
    private boolean hiveFieldKnown = false;
    private double hiveFieldX = 0, hiveFieldY = 0;

    // Lock (hold) target
    private double holdAngleDeg = 0, holdHeadingDeg = 0;
    private boolean holdFieldFixed = false;   // true: keep the same direction on the field as the robot turns
    private boolean manualHold = false;       // the driver moved it by hand: hold there, not at the old hive spot
    private boolean forwardWhenLost = false;  // no tags: face forward and lock (drive TeleOp)
    private final ElapsedTime sinceManual = new ElapsedTime();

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

    /** True when the encoder is plugged in and it moved during the self-check. */
    public boolean hasEncoder() { return encoder != null && encoderWorks; }

    public void setTrackingEnabled(boolean enabled) { trackingEnabled = enabled; }
    public boolean isTrackingEnabled() { return trackingEnabled; }

    /** true: with no tags in view, face straight forward and lock there (instead of odometry aim or holding). */
    public void setForwardWhenLost(boolean on) { forwardWhenLost = on; }

    // ---- encoder learning state ----
    private double encoderSign = 1, encoderScale = 1;
    private int encoderGlitches = 0;
    private boolean encoderWorks = true, directionLearned = false;
    private double sumProduct = 0, sumAngleMoved = 0, sumCameraMoved = 0;
    private double prevFrameTx = Double.NaN, prevFrameAngle = 0, prevFrameHeading = 0;
    private HiveTracker.Cell prevFrameCell = null;
    private String learnNote = null;

    /**
     * Compares this frame with the last one: how far the encoder says the turret turned against
     * how far the hive moved in the picture. Turning left (angle up) moves the hive right (tx up),
     * so the two should change together, by about the same amount.
     */
    private void learnFromFrame(HiveTracker tracker, RobotMotion motion) {
        if (encoder == null || !encoderWorks) return;
        double tx = tracker.getRawTx();
        double angleThen = historyAngle(tracker.getFrameAgeMs());
        double headingThen = historyHeading(tracker.getFrameAgeMs(), motion.getHeadingDeg());
        boolean usable = !Double.isNaN(tx) && !Double.isNaN(prevFrameTx)
                && tracker.getTargetCell() == prevFrameCell
                && Math.abs(motion.getYawRateDegPerSec()) < LEARN_MAX_ROBOT_TURN
                && Math.hypot(motion.getRobotVxForward(), motion.getRobotVyLeft()) < LEARN_MAX_ROBOT_SPEED;
        if (usable) {
            double dAngle = angleThen - prevFrameAngle;
            // The hive slides right in the picture when the turret turns left AND when the robot
            // turns left, so take the robot's turn out to get the turret's real turn.
            double dTx = (tx - prevFrameTx) - (headingThen - prevFrameHeading);
            if (Math.abs(dAngle) > 0.3 && Math.abs(dAngle) < 15 && Math.abs(dTx) < 15) {
                sumProduct += dAngle * dTx;
                sumAngleMoved += Math.abs(dAngle);
                sumCameraMoved += Math.abs(dTx);
            } else if (Math.abs(dAngle) <= 0.3 && Math.abs(dTx) > 3) {
                sumCameraMoved += Math.abs(dTx);   // the picture moved but the encoder didn't
            }
        }
        prevFrameTx = tx;
        prevFrameAngle = angleThen;
        prevFrameHeading = headingThen;
        prevFrameCell = tracker.getTargetCell();

        if (sumCameraMoved > 3 * LEARN_DEG && sumAngleMoved < 2) {
            encoderWorks = false;   // the turret clearly moved, the encoder didn't
            learnNote = "The turret encoder doesn't change when the turret moves, so it aims with the camera only. "
                    + "Check the turretEncoder wire and port.";
            return;
        }
        if (sumAngleMoved < LEARN_DEG) return;
        boolean backwards = sumProduct < 0;
        double ratio = sumCameraMoved / sumAngleMoved;   // camera degrees per encoder degree
        if (backwards) {
            encoderSign = -encoderSign;
            angleDeg = -angleDeg;
        }
        boolean rescale = LEARN_SCALE && (ratio < 0.7 || ratio > 1.4);
        if (rescale) {
            // Scale toward what the camera saw (half the gap each time, so one noisy batch can't swing it).
            double newScale = Range.clip(encoderScale * (1 + 0.5 * (ratio - 1)), 1 - MAX_SCALE_CHANGE, 1 + MAX_SCALE_CHANGE);
            angleDeg = angleDeg / encoderScale * newScale;
            encoderScale = newScale;
        }
        if (backwards || rescale) {
            histN = 0;   // older angles were counted the old way
            haveBearing = false;
            haveFrame = false;   // the last picture's turret angle is in the old units
            prevFrameTx = Double.NaN;
            learnNote = String.format(java.util.Locale.US,
                    "Encoder learned: %s, angle scale %.2f. To make it permanent set ENCODER_DIRECTION = %.1f%s in Turret.java.",
                    encoderSign < 0 ? "it counted backwards" : "direction ok", encoderScale,
                    ENCODER_DIRECTION * encoderSign,
                    Math.abs(encoderScale - 1) > 0.05 ? String.format(java.util.Locale.US,
                            " and SERVO_TURNS_PER_TURRET_TURN = %.2f", SERVO_TURNS_PER_TURRET_TURN / encoderScale) : "");
            sumProduct = sumAngleMoved = sumCameraMoved = 0;
            return;               // check again with the fix in place
        }
        directionLearned = true;   // agrees with the camera: use the encoder aim from now on
        sumProduct = sumAngleMoved = sumCameraMoved = 0;
    }

    /**
     * Call once per loop, after tracker.update() and motion.update().
     * @param manualPower driver override (-1..1), 0 when not used
     */
    public void update(HiveTracker tracker, RobotMotion motion, double manualPower) {
        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();
        readAngle();
        if (hasEncoder()) {
            double raw = ENCODER_DIRECTION * encoderSign * encoderScale * lastServoStepDeg / SERVO_TURNS_PER_TURRET_TURN / dt;
            turretSpeedDps += SPEED_FILTER * (raw - turretSpeedDps);
        } else {
            turretSpeedDps = 0;
        }

        // Check the encoder against the camera on every new frame (no extra movement).
        if (tracker.hasTarget() && tracker.isNewFrame()) learnFromFrame(tracker, motion);

        // How fast the hive slides across the picture from the robot driving (deg/s, + = left).
        // Driving to the camera's right makes the hive slide left.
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

        // +power turns right; robot spinning left (CCW, +rate) needs the turret to turn right,
        // and the hive sliding left needs it to turn left.
        double spinFF = TRACK_DIRECTION * ROBOT_SPIN_FF * (motion.getYawRateDegPerSec() - transRateDps);
        // Holding a fixed direction only needs to cancel the robot's turning.
        double yawFF = TRACK_DIRECTION * ROBOT_SPIN_FF * motion.getYawRateDegPerSec();
        leadDeg = computeLeadDeg(motion);

        State before = state;
        if (manualPower != 0) {
            state = State.MANUAL;
            power = manualPower;
            resetPd();
            setHold(angleDeg, motion.getHeadingDeg(), true);   // let go: it holds right here
            manualHold = true;
            sinceManual.reset();
        } else if (!trackingEnabled) {
            // Auto-aim off: stay still on the robot (like drivetest's lock), pushing back if knocked.
            if (before != State.OFF && before != State.MANUAL) setHold(angleDeg, motion.getHeadingDeg(), false);
            holdFieldFixed = false;
            enter(State.OFF, 0);
            power = hasEncoder() ? holdPower(motion) : 0;
        } else if (tracker.hasTarget() || (haveFrame && lostTimer.seconds() < COAST_SEC)) {
            // Camera-led aim. The camera says where the hive was in its last picture. Between
            // pictures (they're 50-80 ms old) the encoder adds how far the turret has turned since,
            // and the Pinpoint adds how far the robot has turned, so the turret stops pushing once
            // it has turned far enough instead of running past the tags on an old picture.
            boolean encoderHelp = hasEncoder() && directionLearned && !SIMPLE_AIM;
            if (tracker.hasTarget() && tracker.isNewFrame()) {
                double ageMs = tracker.getFrameAgeMs();
                frameTx = tracker.getRawTx() - cameraOffsetDeg(tracker.getTargetRangeIn());
                frameAngle = historyAngle(ageMs);
                frameHeading = historyHeading(ageMs, motion.getHeadingDeg());
                haveFrame = true;
                transSinceFrameDeg = transRateDps * ageMs / 1000.0;   // it already slid this much while the picture was on its way
                seenBearingRobotDeg = frameAngle - frameTx;
                seenHeadingDeg = frameHeading;
                haveBearing = true;
                if (Math.abs(frameTx) > 0.5) lastSeenSide = Math.signum(frameTx);
                if (hasEncoder()) rememberHiveOnField(tracker, motion);
            }
            if (tracker.hasTarget()) { lostTimer.reset(); manualHold = false; }
            // Where the hive is now, + = right of the camera: turning left (turret or robot)
            // moves it further right.
            double e = frameTx + (motion.getHeadingDeg() - frameHeading)
                    + (encoderHelp ? angleDeg - frameAngle : 0) - transSinceFrameDeg - leadDeg;
            enter(tracker.hasTarget() ? State.LOCKED : State.COAST, e);
            error = e;
            aimTargetDeg = angleDeg - e;
            power = aim(e, encoderHelp) + spinFF;
        } else if (forwardWhenLost && manualHold && sinceManual.seconds() < MANUAL_GRACE_SEC) {
            // Just let go of the dpad with no tags: hold there a moment so the camera can find them.
            enter(State.HOLD, 0);
            power = (hasEncoder() ? holdPower(motion) : 0) + yawFF;
        } else if (forwardWhenLost && !manualHold && haveBearing
                && lostTimer.seconds() < COAST_SEC + LOST_KEEP_AIM_SEC) {
            // Just lost the tags: keep pointing at the hive (odometry if it knows where the hive
            // is, otherwise the direction it was last seen in), so the camera finds it again fast.
            if (hasEncoder() && motion.hasOdometry() && hiveFieldKnown) {
                double bearingField = Math.toDegrees(Math.atan2(hiveFieldY - motion.getY(), hiveFieldX - motion.getX()));
                double bearingRobot = bearingField - Math.toDegrees(motion.getFieldHeadingRad());
                error = angleErrorTo(bearingRobot + leadDeg);
                enter(State.ODOMETRY, error);
                power = pd(error, dt) + spinFF;
            } else if (hasEncoder()) {
                if (before != State.HOLD) setHold(seenBearingRobotDeg, seenHeadingDeg, true);
                enter(State.HOLD, 0);
                power = holdPower(motion) + yawFF;
            } else {
                state = State.HOLD;
                power = yawFF;
                resetPd();
            }
        } else if (forwardWhenLost) {
            // No tags for a while: straight forward, locked on the robot, pushing back if knocked.
            if (before != State.FORWARD) setHold(0, motion.getHeadingDeg(), false);
            manualHold = false;
            enter(State.FORWARD, 0);
            power = hasEncoder() ? holdPower(motion) : 0;
        } else if (hasEncoder() && motion.hasOdometry() && hiveFieldKnown) {
            double bearingField = Math.toDegrees(Math.atan2(hiveFieldY - motion.getY(), hiveFieldX - motion.getX()));
            double bearingRobot = bearingField - Math.toDegrees(motion.getFieldHeadingRad());
            enter(State.ODOMETRY, angleErrorTo(bearingRobot + leadDeg));
            error = angleErrorTo(bearingRobot + leadDeg);
            power = pd(error, dt) + spinFF;
        } else if (hasEncoder()) {
            // Tags lost, no field position: lock onto the direction the hive was last seen in
            // (or where the driver let go), turning against the robot so it stays pointed there.
            if (before != State.HOLD) {
                if (manualHold || !haveBearing) setHold(angleDeg, motion.getHeadingDeg(), true);
                else setHold(seenBearingRobotDeg, seenHeadingDeg, true);
            }
            enter(State.HOLD, 0);
            power = holdPower(motion) + yawFF;
        } else if (lostTimer.seconds() < COAST_SEC + HOLD_SEC || !SEARCH_ENABLED) {
            state = State.HOLD;
            power = yawFF;
            resetPd();
        } else {
            search();
        }

        power = Range.clip(power, -1, 1);
        // Never drive past the limits, by hand either. Turning back toward forward always works.
        boolean turningLeft = TRACK_DIRECTION * power < 0;
        boolean movingOut = (turningLeft && turretSpeedDps > 0) || (!turningLeft && turretSpeedDps < 0);
        double coastDeg = movingOut ? Math.abs(turretSpeedDps) * LIMIT_COAST_SEC : 0;
        double roomDeg = (turningLeft ? maxAngle() - angleDeg : angleDeg - minAngle()) - coastDeg;
        atWireLimit = Math.abs(power) > 1e-6 && roomDeg <= 0;
        if (atWireLimit) power = 0;
        else if (USE_LIMITS && Math.abs(power) > 1e-6 && roomDeg < LIMIT_SLOW_DEG) {
            double cap = Math.max(LIMIT_MIN_POWER, Math.abs(power) * roomDeg / LIMIT_SLOW_DEG);
            power = Math.signum(power) * Math.min(Math.abs(power), cap);
        }
        if (USE_LIMITS) {
            // Ended up past a limit (bumped, or coasted): push back inside. +power x TRACK_DIRECTION turns right.
            if (angleDeg > maxAngle()) { power = TRACK_DIRECTION * LIMIT_PUSH_BACK_POWER; atWireLimit = true; }
            else if (angleDeg < minAngle()) { power = -TRACK_DIRECTION * LIMIT_PUSH_BACK_POWER; atWireLimit = true; }
        }
        checkSafety();
        if (safetyStop != null && state != State.MANUAL) { power = 0; state = State.OFF; }
        servo.setPower(power);
        // Tell the tracker which way the camera points on the field, for its next picture.
        tracker.setCameraYawDeg(hasEncoder() ? motion.getHeadingDeg() + angleDeg : Double.NaN);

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

    /**
     * Power toward the hive: P plus a minimum push, with a deadband so it sits still once it's
     * close. With the encoder helping, the aim already accounts for the camera delay, so it can push
     * harder. Camera-only aim stays gentle, since it can only react to old pictures.
     */
    private double aim(double err, boolean encoderHelp) {
        double a = Math.abs(err);
        if (a <= AIM_DEADBAND_DEG) settled = true;
        else if (a > AIM_RELOCK_DEG) settled = false;
        if (settled) return 0;
        double kp = encoderHelp ? AIM_KP : SIMPLE_KP;
        double ks = encoderHelp ? AIM_KS : SIMPLE_KS;
        double max = encoderHelp ? AIM_MAX_POWER : SIMPLE_MAX_POWER;
        // Turning right (speed < 0) shrinks a + error, so adding kd * speed takes power off while
        // closing in and adds it when the turret is drifting the wrong way. Only the turret's own
        // turn is damped: the robot turning is something to follow, not to brake against.
        double damp = encoderHelp ? AIM_KD * turretSpeedDps : 0;
        return TRACK_DIRECTION * Range.clip(kp * err + ks * Math.signum(err) + damp, -max, max);
    }

    private void setHold(double angle, double heading, boolean fieldFixed) {
        holdAngleDeg = angle;
        holdHeadingDeg = heading;
        holdFieldFixed = fieldFixed;
        settled = false;
    }

    /** Push back toward the hold angle (P + minimum push, deadband with hysteresis). */
    private double holdPower(RobotMotion motion) {
        double target = holdAngleDeg - (holdFieldFixed ? motion.getHeadingDeg() - holdHeadingDeg : 0);
        error = angleErrorTo(target);
        aimTargetDeg = angleDeg - error;
        double a = Math.abs(error);
        if (a <= HOLD_DEADBAND_DEG) settled = true;
        else if (a > HOLD_RELOCK_DEG) settled = false;
        if (settled) return 0;
        return TRACK_DIRECTION * Range.clip(HOLD_KP * error + HOLD_KS * Math.signum(error), -HOLD_MAX_POWER, HOLD_MAX_POWER);
    }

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
        double m = !USE_LIMITS ? -1e6 : hasEncoder() ? MIN_ANGLE_DEG : EST_MIN_ANGLE_DEG;
        return Double.isNaN(rightLimitDeg) ? m : Math.max(m, -rightLimitDeg);
    }
    private double maxAngle() {
        double m = !USE_LIMITS ? 1e6 : hasEncoder() ? MAX_ANGLE_DEG : EST_MAX_ANGLE_DEG;
        return Double.isNaN(leftLimitDeg) ? m : Math.min(m, leftLimitDeg);
    }

    private double leftLimitDeg = Double.NaN, rightLimitDeg = Double.NaN;

    // ---- safety stop ----
    private String safetyStop = null;
    private double pushStartAngle = 0, pushSign = 0;
    private final ElapsedTime pushTimer = new ElapsedTime();

    /** Why the turret turned itself off, or null if it's fine. */
    public String safetyStop() { return safetyStop; }

    /** What the camera check found, when it changed something, else null. */
    public String encoderNote() { return learnNote; }

    /** Short encoder status for the screen. */
    public String encoderDirection() {
        if (encoder == null) return "not in the config";
        if (!encoderWorks) return "not working, camera-only aim";
        if (!directionLearned) return String.format(java.util.Locale.US, "checking with the camera (%.0f of %.0f deg)", sumAngleMoved, LEARN_DEG);
        return encoderSign < 0 || Math.abs(encoderScale - 1) > 0.05 ? "fixed by the camera" : "ok";
    }

    /**
     * Watches the encoder against the push. Pushing left should make the angle go up. If it goes
     * the other way, or the turret ends up well past a limit, stop for good (this OpMode).
     */
    private void checkSafety() {
        if (safetyStop != null || !hasEncoder() || state == State.MANUAL) { pushSign = 0; return; }
        if (angleDeg > maxAngle() + PAST_LIMIT_STOP_DEG || angleDeg < minAngle() - PAST_LIMIT_STOP_DEG) {
            safetyStop = String.format(java.util.Locale.US,
                    "%.0f deg is past its limits (%.0f to %.0f). Check ENCODER_DIRECTION and the gear ratio.",
                    angleDeg, minAngle(), maxAngle());
            return;
        }
        double expected = -Math.signum(TRACK_DIRECTION * power);   // +1 = angle should go up (left)
        if (Math.abs(power) < 0.12) { pushSign = 0; return; }
        if (expected != pushSign) { pushSign = expected; pushStartAngle = angleDeg; pushTimer.reset(); return; }
        double moved = (angleDeg - pushStartAngle) * expected;
        if (moved < -WRONG_WAY_DEG && pushTimer.seconds() > WRONG_WAY_MIN_PUSH_SEC) {
            safetyStop = "it moved the opposite way from the push, so the encoder and the servo disagree. "
                    + "Flip ENCODER_DIRECTION in Turret.java.";
        } else if (moved > WRONG_WAY_DEG) {
            pushStartAngle = angleDeg;   // moving the right way, keep checking from here
        }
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
        servoTotalDeg = turretDeg * SERVO_TURNS_PER_TURRET_TURN / (ENCODER_DIRECTION * encoderSign * encoderScale);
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
            if (Math.abs(d) > ENCODER_MAX_STEP_DEG && encoderGlitches < 2) {
                encoderGlitches++;   // a one-off bad reading: skip it, keep the last good one
                lastServoStepDeg = 0;
                return;
            }
            encoderGlitches = 0;
            servoTotalDeg += d;
            lastServoStepDeg = d;
        }
        lastRawDeg = raw;
        angleDeg = ENCODER_DIRECTION * encoderSign * encoderScale * servoTotalDeg / SERVO_TURNS_PER_TURRET_TURN;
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
    /** How fast the turret is turning, deg/s, + = left. 0 without a working encoder. */
    public double getSpeedDegPerSec() { return turretSpeedDps; }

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
        if (atWireLimit) telemetry.addLine("TURRET AT THE WIRE LIMIT. Unwind with the dpad, face it forward, press A to zero.");
        telemetry.addData("Turret", "%s, %.1f deg off, power %.2f%s", state, error, power, settled ? ", settled" : "");
        telemetry.addData("Turret angle", hasEncoder()
                ? String.format(java.util.Locale.US, "%.1f deg, going to %.1f (encoder %.3f V)", angleDeg, aimTargetDeg, rawVolts)
                : String.format(java.util.Locale.US, "about %.0f deg, going to %.0f (no encoder, estimated)", angleDeg, aimTargetDeg));
        if (leadDeg != 0) telemetry.addData("Lead", "%.1f deg", leadDeg);
        if (hiveFieldKnown) telemetry.addData("Hive at", "x %.1f, y %.1f", hiveFieldX, hiveFieldY);
    }
}
