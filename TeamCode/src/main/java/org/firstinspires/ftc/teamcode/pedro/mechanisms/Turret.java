package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker;

/**
 * Turret on an Axon servo in continuous mode, aimed by the Limelight mounted ON the turret.
 *
 * Because the camera turns with the turret, the tag's tx (degrees left/right of center)
 * IS the turret's aiming error. The turret turns until tx = 0.
 *
 * States:
 *   OFF      auto-tracking turned off, turret stopped
 *   MANUAL   driver is nudging it (overrides everything while held)
 *   LOCKED   tags visible: closed-loop on tx (P + D + static-friction kick)
 *   HOLD     tags just lost (< HOLD_SEC): stay put, only counter the robot's own turning,
 *            so a ball/robot blocking the camera for a moment doesn't make it wander
 *   SEARCH   lost longer: sweep back and forth, starting toward where the tags were last
 *            seen. The sweep reverses so the turret never winds more than about one sweep
 *            in either direction (no encoder yet, so we can't know the real angle).
 */
public class Turret {

    public enum State { OFF, MANUAL, LOCKED, HOLD, SEARCH }

    // ---- Direction: flip to -1 if the turret turns AWAY from the tags ----
    public static double TRACK_DIRECTION = 1.0;

    // ---- Lock-on tuning (power per degree of tx) ----
    public static double kP = 0.025;           // main correction
    public static double kD = 0.0015;          // damping, stops overshoot
    public static double kS = 0.06;            // min power to get the servo moving
    public static double DEADBAND_DEG = 0.6;   // close enough: stop pushing
    public static double MAX_TRACK_POWER = 1.0;
    public static double ON_TARGET_DEG = 1.5;  // "locked" for shooting

    /** Counter-rotate when the driver turns the robot (power per unit of turn stick).
     *  Start at 0, then raise until the turret stays still while you spin the robot.
     *  If it makes things worse, flip the sign. */
    public static double ROBOT_TURN_FF = 0.0;

    // ---- Lost-target behaviour ----
    public static double HOLD_SEC = 0.75;
    public static boolean SEARCH_ENABLED = true;
    public static double SEARCH_POWER = 0.25;
    public static double SEARCH_SWEEP_SEC = 1.5; // first sweep; later sweeps are twice this

    private final CRServo servo;
    private State state = State.OFF;
    private boolean trackingEnabled = true;

    private final ElapsedTime lostTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sweepTimer = new ElapsedTime();
    private double lastError = 0;
    private double lastSeenSide = 1;  // +1 tags were last to the right, -1 left
    private double searchDir = 1;
    private double searchLegSec = 0;
    private double power = 0;
    private double error = 0;

    public Turret(HardwareMap hardwareMap, String name) {
        servo = hardwareMap.get(CRServo.class, name);
        servo.setPower(0);
    }

    public void setTrackingEnabled(boolean enabled) { trackingEnabled = enabled; }
    public boolean isTrackingEnabled() { return trackingEnabled; }

    /**
     * Call once per loop.
     * @param tracker      already updated this loop
     * @param manualPower  driver override (-1..1), 0 when not used
     * @param robotTurn    the drive turn command (-1..1), used to counter-rotate
     */
    public void update(HiveTracker tracker, double manualPower, double robotTurn) {
        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();

        double counterTurn = -ROBOT_TURN_FF * robotTurn;

        if (manualPower != 0) {
            state = State.MANUAL;
            power = manualPower;
            lastError = 0;
        } else if (!trackingEnabled) {
            state = State.OFF;
            power = 0;
        } else if (tracker.hasTarget()) {
            if (state != State.LOCKED) lastError = tracker.getTargetTx(); // no D kick on re-acquire
            state = State.LOCKED;
            lostTimer.reset();

            error = tracker.getTargetTx();
            lastSeenSide = Math.signum(error) == 0 ? lastSeenSide : Math.signum(error);
            double derivative = (error - lastError) / dt;
            lastError = error;

            double out = 0;
            if (Math.abs(error) > DEADBAND_DEG) {
                out = kP * error + kD * derivative + kS * Math.signum(error);
            }
            power = TRACK_DIRECTION * Range.clip(out, -MAX_TRACK_POWER, MAX_TRACK_POWER) + counterTurn;
        } else if (lostTimer.seconds() < HOLD_SEC || !SEARCH_ENABLED) {
            state = State.HOLD;
            power = counterTurn;
        } else {
            if (state != State.SEARCH) {
                // start a new search toward the side the tags disappeared on
                searchDir = lastSeenSide;
                searchLegSec = SEARCH_SWEEP_SEC;
                sweepTimer.reset();
            } else if (sweepTimer.seconds() > searchLegSec) {
                searchDir = -searchDir;
                searchLegSec = 2 * SEARCH_SWEEP_SEC; // sweep across the starting point and past it
                sweepTimer.reset();
            }
            state = State.SEARCH;
            power = TRACK_DIRECTION * searchDir * SEARCH_POWER + counterTurn;
        }

        power = Range.clip(power, -1, 1);
        servo.setPower(power);
    }

    public State getState() { return state; }

    /** Locked on and centered within ON_TARGET_DEG. */
    public boolean isOnTarget() {
        return state == State.LOCKED && Math.abs(error) < ON_TARGET_DEG;
    }

    public void stop() {
        power = 0;
        servo.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret", "%s  power %.2f  err %.1f deg", state, power,
                state == State.LOCKED ? error : 0.0);
    }
}
