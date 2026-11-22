package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;

/**
 * How the robot knows if it SHOT a ball or GRABBED a ball.
 *
 *  SHOT:    every ball through the launcher pulls its speed down for a moment.
 *           Launcher drops more than SHOT_DIP_RPM below target -> 1 shot.
 *
 *  GRABBED, best way: a distance sensor named "ballSensor" (REV 2m Distance or REV Color
 *           Sensor V3) where balls pass inside the intake. Something closer than
 *           BALL_SENSOR_IN = a ball. Each new ball = 1 grab. Very reliable.
 *  GRABBED, no sensor: the intake motor "feels" the ball. Either signal counts (forgiving):
 *           - current jumps GRAB_AMPS_ABOVE_BASE over normal, OR
 *           - intake speed drops more than GRAB_RPM_DROP_FRACTION below normal.
 *           Works, but less reliable (balls that slide in easily can be missed).
 *
 *  LOADED (REV Color Sensor V3 named "loadedSensor", where the next ball waits under the
 *           turret gate): a ball closer than LOADED_SENSOR_IN = loaded and ready to shoot.
 *           - While shooting, the spot staying EMPTY for EMPTY_CONFIRM_SEC = really out of balls
 *             (catches a missed shot count).
 *           - If it sees a ball but the count says 0, the count is fixed to 1.
 *
 * Thresholds are GUESSES until tested: run AutoTest -> "6 BALL COUNTING".
 */
public class BallCounter {
    /** How many balls the robot can hold. The rules preload 4 (manual 10.3.4). SET to your robot. */
    public static int CAPACITY = 4;
    public static int PRELOADS = 4;

    public static double SHOT_DIP_RPM = 250;
    public static double REARM_RPM = 120;
    public static double GRAB_AMPS_ABOVE_BASE = 1.2;
    /** Ignore the intake's start-up current surge this long after it turns on. */
    public static double GRAB_IGNORE_AFTER_START_SEC = 0.4;
    /** Min time between two counted grabs (one ball = one bump). */
    public static double GRAB_MIN_GAP_SEC = 0.25;
    /** No sensor: intake slowing this much (fraction of normal speed) also means a ball. */
    public static double GRAB_RPM_DROP_FRACTION = 0.2;
    /** With "ballSensor": closer than this = a ball is in front of the sensor. */
    public static double BALL_SENSOR_IN = 2.5;

    private final DistanceSensor ballSensor;
    /** REV Color Sensor V3 at the waiting spot (it also works as a short-range distance sensor). */
    private final DistanceSensor loadedSensor;
    private final NormalizedColorSensor loadedColor;
    /** With "loadedSensor": closer than this = a ball is waiting there. */
    public static double LOADED_SENSOR_IN = 1.5;
    /** Shooting + waiting spot empty this long = out of balls. */
    public static double EMPTY_CONFIRM_SEC = 0.25;
    private boolean loaded = false;
    private final ElapsedTime sinceLoaded = new ElapsedTime();
    private boolean sensorSawBall = false;
    private double rpmBase = Double.NaN;

    /** No sensor: counts from the motors only. */
    public BallCounter() { ballSensor = null; loadedSensor = null; loadedColor = null; }

    /** Uses the "ballSensor" distance sensor if it's in the config, motors otherwise. */
    public BallCounter(HardwareMap hardwareMap) {
        DistanceSensor d;
        try { d = hardwareMap.get(DistanceSensor.class, "ballSensor"); } catch (Exception e) { d = null; }
        ballSensor = d;
        DistanceSensor l;
        NormalizedColorSensor c;
        try { l = hardwareMap.get(DistanceSensor.class, "loadedSensor"); } catch (Exception e) { l = null; }
        try { c = hardwareMap.get(NormalizedColorSensor.class, "loadedSensor"); } catch (Exception e) { c = null; }
        loadedSensor = l;
        loadedColor = c;
    }

    public boolean hasLoadedSensor() { return loadedSensor != null; }

    /** A ball is waiting at the launcher (false without the sensor). */
    public boolean isLoaded() { return loaded; }

    /** Seconds the waiting spot has been empty (0 while a ball is there, or without the sensor). */
    public double secEmpty() { return loadedSensor == null || loaded ? 0 : sinceLoaded.seconds(); }

    /** With the loaded sensor: shooting and the waiting spot has stayed empty -> out of balls. */
    public boolean confirmedEmptyWhileShooting(boolean feeding) {
        return loadedSensor != null && feeding && secEmpty() > EMPTY_CONFIRM_SEC;
    }

    /** Color seen by the loaded sensor as "r g b" (for telemetry), or "" without it. */
    public String loadedColorText() {
        if (loadedColor == null) return "";
        NormalizedRGBA c = loadedColor.getNormalizedColors();
        return String.format(java.util.Locale.US, "r%.2f g%.2f b%.2f", c.red, c.green, c.blue);
    }

    public boolean hasSensor() { return ballSensor != null; }

    /** True if the sensor sees a ball right now (false without a sensor). */
    public boolean sensorSeesBall() { return sensorSawBall; }

    public String grabMethod() { return hasSensor() ? "ball sensor" : "intake motor (current or slow-down)"; }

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
        // ---- loaded sensor ----
        if (loadedSensor != null) {
            loaded = loadedSensor.getDistance(DistanceUnit.INCH) < LOADED_SENSOR_IN;
            if (loaded) {
                sinceLoaded.reset();
                if (balls == 0) balls = 1;   // a ball IS there: fix an undercount
            }
        }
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
        if (ballSensor != null) {
            boolean see = ballSensor.getDistance(DistanceUnit.INCH) < BALL_SENSOR_IN;
            if (see && !sensorSawBall && intaking) {   // a NEW ball arrived
                grabsTotal++;
                balls = Math.min(CAPACITY, balls + 1);
                sinceGrab.reset();
            }
            sensorSawBall = see;
            return;
        }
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
                sinceGrab.reset();   // stay "in the bump" until the current settles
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
