package org.firstinspires.ftc.teamcode.pedro.auto;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;

/**
 * Counts balls with NO extra sensor, using motors we already have.
 *
 *  SHOT:    every ball that goes through the launcher pulls its speed down for a moment.
 *           Launcher drops more than SHOT_DIP_RPM below target -> 1 shot. It must recover to
 *           within REARM_RPM of target before the next dip counts.
 *  GRABBED: the intake works harder for a moment when it grabs a ball. Intake current jumps
 *           more than GRAB_AMPS_ABOVE_BASE over its normal running current -> 1 ball in.
 *
 * Both thresholds are GUESSES until tested: run AutoTest -> BALL_COUNTER and watch the
 * numbers while feeding real balls, then set them here.
 */
public class BallCounter {
    public static int CAPACITY = 3;
    public static int PRELOADS = 3;

    public static double SHOT_DIP_RPM = 250;
    public static double REARM_RPM = 120;
    public static double GRAB_AMPS_ABOVE_BASE = 1.2;
    /** Ignore the intake's start-up current surge this long after it turns on. */
    public static double GRAB_IGNORE_AFTER_START_SEC = 0.4;
    /** Min time between two counted grabs (one ball = one bump). */
    public static double GRAB_MIN_GAP_SEC = 0.25;

    private int balls = PRELOADS;
    private int shotsTotal = 0, grabsTotal = 0;

    private boolean dipArmed = true;
    private double minRpmInDip = 0;
    private double ampsBase = Double.NaN;
    private boolean wasIntaking = false;
    private final ElapsedTime sinceIntakeOn = new ElapsedTime();
    private final ElapsedTime sinceGrab = new ElapsedTime();
    private final ElapsedTime sinceShot = new ElapsedTime();

    /** Call once per loop after shooter.update(). */
    public void update(Shooter shooter) {
        // ---- shots ----
        if (shooter.isFeeding()) {
            double target = shooter.getTargetRpm();
            double rpm = shooter.getLauncherRpm();
            if (dipArmed && rpm < target - SHOT_DIP_RPM) {
                dipArmed = false;
                minRpmInDip = rpm;
                shotsTotal++;
                balls = Math.max(0, balls - 1);
                sinceShot.reset();
            } else if (!dipArmed) {
                minRpmInDip = Math.min(minRpmInDip, rpm);
                if (rpm > target - REARM_RPM) dipArmed = true;
            }
        } else {
            dipArmed = true;
        }

        // ---- grabs ----
        boolean intaking = shooter.isIntaking() && !shooter.isFeeding();
        if (intaking && !wasIntaking) { sinceIntakeOn.reset(); ampsBase = Double.NaN; }
        wasIntaking = intaking;
        if (intaking && sinceIntakeOn.seconds() > GRAB_IGNORE_AFTER_START_SEC) {
            double amps = shooter.getIntakeAmps();
            if (Double.isNaN(ampsBase)) ampsBase = amps;
            if (amps > ampsBase + GRAB_AMPS_ABOVE_BASE) {
                if (sinceGrab.seconds() > GRAB_MIN_GAP_SEC) {
                    grabsTotal++;
                    balls = Math.min(CAPACITY, balls + 1);
                }
                sinceGrab.reset();   // stay "in the bump" until the current settles
            } else {
                ampsBase = 0.98 * ampsBase + 0.02 * amps;   // slowly follow normal running current
            }
        }
    }

    public int balls() { return balls; }
    public boolean isFull() { return balls >= CAPACITY; }
    public boolean isEmpty() { return balls <= 0; }
    public int shotsTotal() { return shotsTotal; }
    public int grabsTotal() { return grabsTotal; }
    public double secSinceShot() { return sinceShot.seconds(); }
    public double secSinceGrab() { return sinceGrab.seconds(); }
    public double lastDipMinRpm() { return minRpmInDip; }
    public double ampsBase() { return ampsBase; }

    /** PRETEND mode: count a shot / a grab without any motor. */
    public void pretendShot() { if (balls > 0) { balls--; shotsTotal++; sinceShot.reset(); } }
    public void pretendGrab() { if (balls < CAPACITY) { balls++; grabsTotal++; sinceGrab.reset(); } }

    /** Overwrite the count (e.g. assume empty after giving up on a shot). */
    public void set(int n) { balls = Math.max(0, Math.min(CAPACITY, n)); }

    public void resetGrabTimer() { sinceGrab.reset(); }
    public void resetShotTimer() { sinceShot.reset(); }

    public String describe() {
        return String.format("%d/%d balls  (shots %d, grabs %d)", balls, CAPACITY, shotsTotal, grabsTotal);
    }
}
