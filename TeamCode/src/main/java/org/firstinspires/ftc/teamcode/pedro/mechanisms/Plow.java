package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.subsystems.AutoSettings.Flower;

/**
 * Garden plow ("plow" servo). Positions found with PlowServoTune.
 *
 * At a flower every auto does the same thing:
 *   1. stop out in front of the flower and fold the plow down (waits FOLD_SEC),
 *   2. creep in slowly (CREEP_POWER) with the intake on,
 *   3. sit while the pollen unloads (the auto's pickup wait),
 *   4. back straight out with the plow still down (BACK_OUT_POWER),
 *   5. fold the plow up (waits FOLD_SEC), then carry on.
 * The plow stays up everywhere else, and it's sent up when the OpMode starts.
 * If there's no "plow" in the config, every call does nothing and the waits are skipped.
 */
public class Plow {

    /** Folded up and down (plowing) positions, from PlowServoTune. Cleared for new ones: until
     *  both are set the plow servo is never moved. Old: UP_POS = 0.370, DOWN_POS = 0.780. */
    public static double UP_POS = Double.NaN;
    public static double DOWN_POS = Double.NaN;
    /** Time for the plow to swing all the way down or up. */
    public static double FOLD_SEC = 0.5;
    /** Creep speed into a flower with the plow down (the old creep was 0.35). */
    public static double CREEP_POWER = 0.25;
    /** With the plow down the robot stops this much farther out of a flower than without it,
     *  since the plow sticks out ahead of the intake. It was driving in too deep. */
    public static double STOP_SHORT_IN = 4;
    /** Speed backing out of a flower with the plow down. */
    public static double BACK_OUT_POWER = 0.35;
    /** Barely moving while backing out (the plow dragging): back out at this power instead. */
    public static double BACK_OUT_PUSH_POWER = 0.6;
    /** The plow only folds up once the robot is this far back from the deepest point it reached
     *  in the flower. It used to fold as soon as the robot slowed down, still in the flower,
     *  and snapped the plow off. */
    public static double CLEAR_IN = 12;
    /** Where it backs out to: this far back from the deepest point (past CLEAR_IN on purpose). */
    public static double BACK_OUT_IN = 16;
    /** Lift anyway after this long, so the auto can't freeze here. */
    public static double BACK_OUT_MAX_SEC = 4.0;   // was 2.0
    /** Use the plow at the two flowers. */
    public static boolean AT_FLOWERS = true;
    /** Use the plow at the garden too. Off: the garden is a pickup off the floor, not a flower. */
    public static boolean AT_GARDEN = false;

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
    public static boolean usedAt(Flower f) { return f == Flower.GARDEN ? AT_GARDEN : AT_FLOWERS; }

    /** Extra time the plow adds to a pickup, for the park timers. */
    public static double extraSec(Flower f) { return usedAt(f) ? 2 * FOLD_SEC + 1.0 : 0; }

    /** The spot BACK_OUT_IN straight back from deep, for a robot facing headingRad into the flower. */
    public static Pose backOutTarget(Pose deep, double headingRad) {
        return new Pose(deep.x() - BACK_OUT_IN * Math.cos(headingRad),
                deep.y() - BACK_OUT_IN * Math.sin(headingRad), headingRad);
    }

    public void down() { set(true); }
    public void up() { set(false); }

    private void set(boolean d) {
        if (servo == null) { down = d; return; }
        if (d != down || first) moved.reset();   // the first call always counts as moving
        first = false;
        down = d;
        if (hasPositions()) servo.setPosition(d ? DOWN_POS : UP_POS);
    }

    /** False until UP_POS and DOWN_POS are filled in from PlowServoTune. */
    public static boolean hasPositions() { return !Double.isNaN(UP_POS) && !Double.isNaN(DOWN_POS); }

    public boolean isDown() { return down; }

    /** Done swinging (right away with no servo). */
    public boolean isSettled() { return servo == null || moved.seconds() >= FOLD_SEC; }

    public String describe() {
        if (servo == null) return "no \"plow\" servo in the config";
        if (!hasPositions()) return "not moving, no positions yet (run PlowServoTune)";
        return (down ? "down" : "up") + (isSettled() ? "" : ", moving");
    }
}
