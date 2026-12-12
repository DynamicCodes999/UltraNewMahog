package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import static org.firstinspires.ftc.teamcode.pedro.RobotSettings.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.Flower;

/**
 * Garden plow ("plow" servo). Positions found with PlowServoTune.
 *
 * At a flower every auto does the same thing:
 *   1. stop out in front of the flower and fold the plow down (waits PLOW_FOLD_SEC),
 *   2. creep in slowly (PLOW_CREEP_POWER) with the intake on,
 *   3. sit while the pollen unloads (the auto's pickup wait),
 *   4. back straight out with the plow still down (PLOW_BACK_OUT_POWER),
 *   5. fold the plow up (waits PLOW_FOLD_SEC), then carry on.
 * The plow stays up everywhere else, and it's sent up when the OpMode starts.
 * If there's no "plow" in the config, every call does nothing and the waits are skipped.
 */
public class Plow {

    // Tuning numbers are in RobotSettings (PLOW_...).

    private final Servo servo;
    private boolean down = false, first = true;
    private final ElapsedTime moved = new ElapsedTime();

    /** Autos: folds the plow up right away, in INIT. */
    public Plow(HardwareMap hardwareMap) { this(hardwareMap, true); }

    /** foldUpNow false: nothing moves until up() or down() (TeleOp calls up() after start). */
    public Plow(HardwareMap hardwareMap, boolean foldUpNow) {
        Servo s;
        try { s = hardwareMap.get(Servo.class, "plow"); } catch (Exception e) { s = null; }
        servo = s;
        if (foldUpNow) up();
    }

    /** Flip between down and up. */
    public void toggle() { if (down) up(); else down(); }

    public boolean isConnected() { return servo != null; }

    /** Whether the autos put the plow down at this pickup spot. */
    public static boolean usedAt(Flower f) { return f == Flower.GARDEN ? PLOW_AT_GARDEN : PLOW_AT_FLOWERS; }

    /** Extra time the plow adds to a pickup, for the park timers. */
    public static double extraSec(Flower f) { return usedAt(f) ? 2 * PLOW_FOLD_SEC + 1.0 : 0; }

    /** The spot PLOW_BACK_OUT_IN straight back from deep, for a robot facing headingRad into the flower. */
    public static Pose backOutTarget(Pose deep, double headingRad) {
        return new Pose(deep.x() - PLOW_BACK_OUT_IN * Math.cos(headingRad),
                deep.y() - PLOW_BACK_OUT_IN * Math.sin(headingRad), headingRad);
    }

    public void down() { set(true); }
    public void up() { set(false); }

    private void set(boolean d) {
        if (servo == null) { down = d; return; }
        if (d != down || first) moved.reset();   // the first call always counts as moving
        first = false;
        down = d;
        if (hasPositions()) servo.setPosition(d ? PLOW_DOWN_POS : PLOW_UP_POS);
    }

    /** False until PLOW_UP_POS and PLOW_DOWN_POS are filled in from PlowServoTune. */
    public static boolean hasPositions() { return !Double.isNaN(PLOW_UP_POS) && !Double.isNaN(PLOW_DOWN_POS); }

    public boolean isDown() { return down; }

    /** Done swinging (right away with no servo). */
    public boolean isSettled() { return servo == null || moved.seconds() >= PLOW_FOLD_SEC; }

    public String describe() {
        if (servo == null) return "no \"plow\" servo in the config";
        if (!hasPositions()) return "not moving, no positions yet (run PlowServoTune)";
        return (down ? "down" : "up") + (isSettled() ? "" : ", moving");
    }
}
