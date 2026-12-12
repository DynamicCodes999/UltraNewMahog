package org.firstinspires.ftc.teamcode.pedro;

/**
 * Every robot number you'd tune, in one place. Change it here and every OpMode gets it on the next
 * deploy: drive, drive split, MoveShootTest, CycleAuto and the other autos and tests.
 *
 * Names tell you who uses them:
 *   TELEOP_...   drive, drive split and MoveShootTest
 *   AUTO_...     CycleAuto, and every other auto or test that doesn't set its own
 *   anything else is the robot itself and is the same in every OpMode
 *
 * Not in here: route points (CycleAuto and FieldMap), Pedro's constants (Constants.java), and
 * hardware facts like encoder ticks per rev.
 */
public final class RobotSettings {
    private RobotSettings() {}

    // =============================== TeleOp ===============================

    // Driving
    public static double TELEOP_DRIVE_POWER = 1.0;          // driving and strafing (was 0.9)
    public static double TELEOP_TURN_POWER = 1.0;           // turning (was 0.9)

    // Launch sequence (LT): while the gate is open
    public static double TELEOP_SHOOT_FEEDER_RPM = 500;     // was 860 in drive, 400 in drive split
    public static double TELEOP_SHOOT_INTAKE_RPM = 1000;    // about 87% of the 1150 RPM motor

    // Intake (RB)
    public static double TELEOP_RB_FEEDER_RPM = 60;         // feeder while RB has the intake on (was 100)

    // Launcher
    public static double TELEOP_LAUNCHER_P = 7.0;           // was 8 briefly
    public static double TELEOP_LAUNCHER_I = 0.0;
    public static double TELEOP_LAUNCHER_D = 1.0;
    public static double TELEOP_LAUNCHER_F = 11.7;
    public static double TELEOP_LAUNCHER_RPM = 2250;        // every shot, while speed from distance is off
    public static boolean TELEOP_SPEED_FROM_DISTANCE = false;   // true: speed from the shot table instead
    public static double TELEOP_NO_DISTANCE_RPM = 2250;     // speed from distance, hive not seen (was 2450)
    public static double TELEOP_HOLD_DISTANCE_SEC = 2.0;    // keep the last camera distance this long
    public static double TELEOP_BALL_FLIGHT_SEC = 0.35;     // corrects the distance while driving toward or away

    // Gate
    public static int TELEOP_GATE_AT_SPEED_LOOPS = 3;       // launcher at speed this many loops in a row...
    public static double TELEOP_GATE_EXTRA_WAIT_SEC = 0.5;  // ...then this much longer before the gate opens (was 2.0)
    public static double TELEOP_BALL_DIP_RPM = 150;         // launcher this far below target = a ball went out

    // Turret by hand
    public static double TELEOP_MANUAL_TURRET_POWER = 0.5;
    public static double TELEOP_REZERO_HOLD_SEC = 1.0;

    // ================================ Auto ================================

    public static double AUTO_DRIVE_POWER = 1.0;

    // Launch sequence: while the gate is open
    public static double AUTO_SHOOT_FEEDER_RPM = 860;       // 75% of the 1150 RPM motor
    public static double AUTO_SHOOT_INTAKE_RPM = 1000;      // about 87% of the 1150 RPM motor

    // Intake
    public static double AUTO_INTAKE_FEEDER_RPM = 60;       // feeder while picking up

    // Launcher
    public static double AUTO_LAUNCHER_P = 7.0;             // 12/4/26. Old: 14 (65 before that), D 0
    public static double AUTO_LAUNCHER_I = 0.0;
    public static double AUTO_LAUNCHER_D = 1.0;
    public static double AUTO_LAUNCHER_F = 11.7;
    public static double AUTO_LAUNCHER_RPM = 2300;          // fixed speed, if both "speed from" are off
    public static boolean AUTO_SPEED_FROM_ODOMETRY = true;  // speed from the distance to the up cell
    public static double AUTO_LAUNCHER_RPM_AT_IN = 47;      // AUTO_LAUNCHER_RPM at this distance...
    public static double AUTO_RPM_PER_IN = 11;              // ...plus this much per inch farther
    public static double AUTO_MIN_LAUNCHER_RPM = 2100, AUTO_MAX_LAUNCHER_RPM = 2700;
    public static boolean AUTO_SPEED_FROM_DISTANCE = false; // speed from the shot solver instead

    // Gate
    public static int AUTO_GATE_AT_SPEED_LOOPS = 3;
    public static double AUTO_GATE_EXTRA_WAIT_SEC = 0.25;
    public static double AUTO_FIRST_GATE_WAIT_SEC = 2.0;
    public static double AUTO_FAR_SIDE_GATE_WAIT_SEC = 0.5;

    // ============================ Shooter (all) ============================

    // Intake
    public static double INTAKE_RPM = 500;
    public static double INTAKE_SHOOT_POWER = 1.0;          // only if HOLD_FEED_SPEED is off
    // Feeder
    public static double FEEDER_STAGE_RPM = 225;            // while intaking: stage balls under the gate
    public static double FEEDER_SHOOT_POWER = 0.75;         // only if HOLD_FEED_SPEED is off (was 1.0)
    // While shooting, the feeder and intake hold the launch sequence RPMs above instead of a plain
    // power, so they don't slow down when the launcher pulls the battery down.
    public static boolean HOLD_FEED_SPEED = true;

    // Launcher
    public static double BOOST_BELOW_RPM = 80;              // full power when this far below target...
    public static double BOOST_UNTIL_RPM = 25;              // ...until this close
    public static double AT_SPEED_TOLERANCE_RPM = 150;

    // Between balls: stop the feeder and intake until the launcher is back up to speed.
    // Off: stopping left the next ball half under the gate, which is where they jammed.
    public static boolean WAIT_FOR_SPEED_BETWEEN_BALLS = false;
    public static double PAUSE_BELOW_RPM = 100;             // a ball just went out: pause
    public static double RESUME_WITHIN_RPM = 50;            // back within this of the target: feed the next one
    public static double MAX_PAUSE_SEC = 0.6;               // never pause longer than this (low battery)

    // Jam: feeder nearly stopped while shooting means a ball is stuck. Back off, then push again.
    public static boolean UNJAM = true;
    public static double JAM_RPM = 200;                     // feeder slower than this while shooting...
    public static double JAM_SEC = 0.25;                    // ...for this long = stuck
    public static double JAM_IGNORE_SEC = 0.3;              // not right after the gate opens
    public static double UNJAM_RPM = 400;                   // backwards at this speed
    public static double UNJAM_SEC = 0.2;                   // for this long
    public static int UNJAM_TRIES = 3;                      // most back-offs in one volley

    // Gate closing: feeder backwards for a moment, so a leftover ball drops back and the gate
    // doesn't close on it. 0 = close right away.
    public static double PULL_BACK_SEC = 0.15;
    public static double PULL_BACK_RPM = 300;

    // Gate servo (tuned 11/29/26, same as drivetest)
    public static double GATE_CLOSED_POS = 0.2;
    public static double GATE_OPEN_POS = 0.13;              // was 0.1 (0.09 before that)
    public static double GATE_OPEN_WAIT_SEC = 2.0;          // gate first opens once at speed this long
    public static double GATE_CLOSE_DELAY_SEC = 0.5;        // stays open this much longer for the last ball (was 1.0)

    // ================================ Turret ================================

    // Servo setup, from TurretServoTune. Measured again 12/10/26: forward and both limits.
    // Range and direction are the old numbers. Any of these five NaN = the turret stays still.
    public static double TURRET_FORWARD_POS = 0.650;        // pointing straight forward (was 0.730)
    public static double TURRET_RANGE_DEG = 333;            // turret degrees for servo 0 to 1 (not measured again)
    public static double TURRET_DIRECTION = 1;              // +1: higher position turns left
    public static boolean TURRET_USE_LIMITS = true;         // false: the whole servo travel
    public static double TURRET_LEFT_LIMIT_POS = 1.0;
    public static double TURRET_RIGHT_LIMIT_POS = 0.010;    // was 0.340
    public static double TURRET_SERVO_SPEED_DEG_PER_SEC = 450;  // how fast it really turns
    public static double TURRET_SERVO_LAG_SEC = 0.06;       // aim this far ahead for the servo's travel

    // Aim
    public static double TURRET_TYPICAL_SHOT_RANGE_IN = 60.0;   // for the camera offset when there's no 3D range
    public static double TURRET_AIM_FILTER = 0.6;           // 1 = jump to the newest aim, lower = smoother
    public static double TURRET_AIM_DEADBAND_DEG = 0.5;     // ignore aim changes smaller than this
    public static double TURRET_ON_TARGET_DEG = 2.0;        // within this for...
    public static int TURRET_ON_TARGET_LOOPS = 2;           // ...this many loops = ready to shoot
    public static double TURRET_MANUAL_DEG_PER_SEC = 120;   // dpad at full power (drive sends 0.5)

    // Shooting while moving
    public static boolean TURRET_LEAD_ENABLED = true;
    public static double TURRET_BALL_SPEED_IN_PER_SEC = 300;
    public static double TURRET_MAX_LEAD_DEG = 20;
    public static boolean TURRET_TRANSLATION_PREDICT = true;
    public static double TURRET_PREDICT_MIN_RANGE_IN = 24;

    // Lost target
    public static double TURRET_COAST_SEC = 0.5;            // tags gone less than this: keep aiming
    public static double TURRET_MANUAL_GRACE_SEC = 1.5;     // after a dpad move with no tags, hold this long
    public static double TURRET_LOST_KEEP_AIM_SEC = 2.0;    // after losing tags, keep aiming this long

    // ================================= Plow =================================

    public static double PLOW_UP_POS = 0.305;               // from PlowServoTune (old 0.370)
    public static double PLOW_DOWN_POS = 0.7;               // (old 0.780). Either NaN = never moves
    public static double PLOW_FOLD_SEC = 0.5;               // time to swing all the way
    public static double PLOW_CREEP_POWER = 0.25;           // creep into a flower with it down
    public static double PLOW_STOP_SHORT_IN = 4;            // stop this much farther out than without the plow
    public static double PLOW_BACK_OUT_POWER = 0.35;
    public static double PLOW_BACK_OUT_PUSH_POWER = 0.6;    // barely moving while backing out: use this
    public static double PLOW_CLEAR_IN = 12;                // only fold up once this far back from the deepest point
    public static double PLOW_BACK_OUT_IN = 16;             // back out this far
    public static double PLOW_BACK_OUT_MAX_SEC = 4.0;       // fold anyway after this long (was 2.0)
    public static boolean PLOW_AT_FLOWERS = true;
    public static boolean PLOW_AT_GARDEN = false;           // off: the garden is a floor pickup
}
