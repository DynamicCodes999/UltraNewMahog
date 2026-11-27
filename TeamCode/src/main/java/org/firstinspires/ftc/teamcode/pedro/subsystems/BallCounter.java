package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;

/**
 * Counts balls shot and grabbed.
 *
 * Shots: each ball through the launcher slows it for a moment. A drop of more than SHOT_DIP_RPM
 * below the target counts as one shot.
 *
 * Grabs: the intake motor feels the ball. Either of these counts: the current jumps
 * GRAB_AMPS_ABOVE_BASE over normal, or the intake slows more than GRAB_RPM_DROP_FRACTION.
 * Balls that slide in easily can be missed.
 *
 * There are no ball sensors yet (no distance or color sensor), so everything comes from the motors.
 *
 * The thresholds are guesses until tested with AutoTest 6 (ball counting).
 */
public class BallCounter {
    /** Balls the robot can hold. The rules preload 4 (manual 10.3.4). */
    public static int CAPACITY = 4;
    public static int PRELOADS = 4;

    public static double SHOT_DIP_RPM = 250;
    public static double REARM_RPM = 120;
    public static double GRAB_AMPS_ABOVE_BASE = 1.2;
    /** Ignore the intake's start-up current surge this long after it turns on. */
    public static double GRAB_IGNORE_AFTER_START_SEC = 0.4;
    /** Shortest time between two counted grabs, so one ball counts once. */
    public static double GRAB_MIN_GAP_SEC = 0.25;
    /** The intake slowing by this fraction of normal speed also counts as a ball. */
    public static double GRAB_RPM_DROP_FRACTION = 0.2;
    private double rpmBase = Double.NaN;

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
        if (intaking && !wasIntaking) { sinceIntakeOn.reset(); ampsBase = Double.NaN; rpmBase = Double.NaN; }
        wasIntaking = intaking;
        if (intaking && sinceIntakeOn.seconds() > GRAB_IGNORE_AFTER_START_SEC) {
            double amps = shooter.getIntakeAmps();
            double rpm = shooter.getIntakeRpm();
            if (Double.isNaN(ampsBase)) ampsBase = amps;
            if (Double.isNaN(rpmBase)) rpmBase = rpm;
            boolean currentBump = amps > ampsBase + GRAB_AMPS_ABOVE_BASE;
            boolean slowDown = rpmBase > 50 && rpm < rpmBase * (1 - GRAB_RPM_DROP_FRACTION);
            if (currentBump || slowDown) {
                if (sinceGrab.seconds() > GRAB_MIN_GAP_SEC) {
                    grabsTotal++;
                    balls = Math.min(CAPACITY, balls + 1);
                }
                sinceGrab.reset();   // wait for the current to settle before counting again
            } else {
                ampsBase = 0.98 * ampsBase + 0.02 * amps;   // slowly follow normal running current
                rpmBase = 0.98 * rpmBase + 0.02 * rpm;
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

    /** Pretend mode: count a shot or a grab without the motors. */
    public void pretendShot() { if (balls > 0) { balls--; shotsTotal++; sinceShot.reset(); } }
    public void pretendGrab() { if (balls < CAPACITY) { balls++; grabsTotal++; sinceGrab.reset(); } }

    /** Set the count, for example to 0 after giving up on a shot. */
    public void set(int n) { balls = Math.max(0, Math.min(CAPACITY, n)); }

    public void resetGrabTimer() { sinceGrab.reset(); }
    public void resetShotTimer() { sinceShot.reset(); }

    public String describe() {
        return String.format(java.util.Locale.US, "%d of %d (%d shot, %d grabbed)", balls, CAPACITY, shotsTotal, grabsTotal);
    }
}
