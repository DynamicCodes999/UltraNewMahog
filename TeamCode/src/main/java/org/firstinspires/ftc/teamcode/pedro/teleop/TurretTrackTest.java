package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.RobotMotion;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker.Alliance;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker.Cell;

/**
 * Test: drive around and check the turret locks onto our alliance's HIVE.
 *
 * INIT:  X = BLUE, B = RED  (also works during the run)
 *
 * Gamepad 1:
 *   Left stick       drive / strafe          Right stick X   turn
 *   Y                auto-tracking on/off    Dpad L/R (hold) manual turret
 *   Dpad UP          force: FAR cell is up   Dpad DOWN       force: AUDIENCE cell is up
 *   Left bumper      back to automatic up/down detection
 *   A                re-zero turret angle (press with the turret facing straight forward)
 *
 * Gamepad 2 (operator / shooter):
 *   Right bumper     intake on/off (feeder stages balls slowly)
 *   Left bumper      hold = eject ("poop")
 *   Left trigger     launcher spin-up on/off (speed set automatically from distance)
 *   Right trigger    hold = SHOOT. Waits until OK to shoot + launcher at speed, then fires
 *                    everything without pausing. Stops if the hive starts tipping.
 *   A                hold = FORCE shoot (skips the safety checks; launcher must be spinning)
 *   Dpad UP          last shot was SHORT  -> more RPM at that distance (learns)
 *   Dpad DOWN        last shot was LONG   -> less RPM at that distance (learns)
 *   X                save the learned shot table to the Control Hub
 *   Back             forget the saved table, go back to the defaults
 *
 * Light: GREEN = OK to shoot (up cell, fresh, not tipping, centered & steady)
 *        YELLOW = sees our hive but not OK (reason on screen)
 *        RED = no tags
 * Rumble: short = lock gained, long = lock lost
 */
@TeleOp(name = "TurretTrackTest", group = "test")
public class TurretTrackTest extends LinearOpMode {

    static final double MANUAL_TURRET_POWER = 0.5;

    /** Time the ball is in the air, seconds. Used to correct distance while driving toward/away. */
    static final double BALL_FLIGHT_SEC = 0.35;
    /** RPM to use when we have no idea how far the hive is. */
    static final double NO_DISTANCE_RPM = 2450;
    /** Keep using the last camera distance this long after the tags drop out. */
    static final double HOLD_DISTANCE_SEC = 2.0;

    @Override
    public void runOpMode() {
        DcMotor leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        Alliance alliance = Alliance.RED;
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        RobotMotion motion = new RobotMotion(hardwareMap);
        Turret turret = new Turret(hardwareMap, "axon");
        Shooter shooter = new Shooter(hardwareMap);
        ShotTable table = new ShotTable();

        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            motion.update();

            telemetry.addLine("Press X for BLUE, B for RED. Turret must face straight forward.");
            telemetry.addData("ALLIANCE", "%s (tags %s)", alliance, alliance == Alliance.RED ? "30-37" : "38-45");
            telemetry.addData("Turret encoder", turret.hasEncoder()
                    ? "found" : "not found: using ESTIMATED angle for wire protection");
            turret.addTelemetry(telemetry);
            tracker.addTelemetry(telemetry);
            motion.addTelemetry(telemetry);
            telemetry.addData("Shot table", (table.isLoadedFromFile() ? "(saved) " : "(defaults) ") + table.describe());
            telemetry.update();
        }

        boolean wasLocked = false;
        double distance = Double.NaN;          // smoothed horizontal distance to the target cell
        String distanceSource = "none";
        ElapsedTime sinceCameraDistance = new ElapsedTime();
        double lastShotDistance = Double.NaN;  // distance when the last volley started
        boolean shooting = false;
        String lastLearn = "";

        while (opModeIsActive()) {
            // ---- Drive ----
            double x = Math.pow(gamepad1.left_stick_x, 3);
            double y = -Math.pow(gamepad1.left_stick_y, 3);
            double turn = Math.pow(gamepad1.right_stick_x, 3);
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

            // ---- Buttons ----
            if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed()) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            if (gamepad1.yWasPressed()) turret.setTrackingEnabled(!turret.isTrackingEnabled());
            if (gamepad1.dpadUpWasPressed()) tracker.forceUpCell(Cell.FAR);
            if (gamepad1.dpadDownWasPressed()) tracker.forceUpCell(Cell.AUDIENCE);
            if (gamepad1.leftBumperWasPressed()) tracker.forceUpCell(null);
            if (gamepad1.aWasPressed()) turret.rezero();

            double manual = 0;
            if (gamepad1.dpad_left) manual = -MANUAL_TURRET_POWER;
            else if (gamepad1.dpad_right) manual = MANUAL_TURRET_POWER;

            // ---- Sense + aim ----
            motion.update();
            tracker.update();
            turret.update(tracker, motion, manual);

            boolean locked = turret.getState() == Turret.State.LOCKED;
            boolean okToShoot = tracker.isShotAllowed() && turret.isSteadyOnTarget();

            // ---- Distance to the hive ----
            double camRange = tracker.getTargetRangeIn();
            double odoRange = turret.getOdometryDistance(motion);
            if (!Double.isNaN(camRange)) {
                distance = Double.isNaN(distance) || !distanceSource.equals("camera")
                        ? camRange : 0.7 * distance + 0.3 * camRange;
                distanceSource = "camera";
                sinceCameraDistance.reset();
            } else if (!Double.isNaN(odoRange)) {
                distance = odoRange;
                distanceSource = "odometry";
            } else if (!Double.isNaN(distance) && sinceCameraDistance.seconds() < HOLD_DISTANCE_SEC) {
                distanceSource = "last seen";
            } else {
                distance = Double.NaN;
                distanceSource = "none";
            }
            // Driving toward the hive while the ball flies = it lands as if we were closer
            double shotDistance = Double.isNaN(distance) ? Double.NaN
                    : Math.max(12, distance - turret.getSpeedTowardTarget(motion) * BALL_FLIGHT_SEC);
            double targetRpm = Double.isNaN(shotDistance) ? NO_DISTANCE_RPM : table.rpmFor(shotDistance);

            // ---- Shooter (gamepad 2) ----
            if (gamepad2.rightBumperWasPressed()) shooter.setIntaking(!shooter.isIntaking());
            if (gamepad2.leftTriggerWasPressed()) shooter.setSpinning(!shooter.isSpinning());
            shooter.setEjecting(gamepad2.left_bumper);
            boolean force = gamepad2.a;
            if (force) shooter.setSpinning(true);

            boolean triggerHeld = gamepad2.right_trigger > 0.5;
            boolean hiveUnsafe = tracker.isTipUnsettled()
                    || (tracker.hasTarget() && tracker.getTargetCell() != tracker.getUpCell());
            if (force) {
                shooting = true;
            } else if (!triggerHeld || !shooter.isSpinning()) {
                shooting = false;
            } else if (!shooting) {
                shooting = okToShoot && shooter.isAtSpeed();   // start only when everything is ready
            } else if (hiveUnsafe) {
                shooting = false;                              // hive tipping / aiming at down cell
            }                                                  // otherwise keep firing, no pausing
            if (shooting && !shooter.isFeeding()) lastShotDistance = shotDistance;
            shooter.setFeeding(shooting);
            shooter.setTargetRpm(targetRpm);
            shooter.update();

            // ---- Learn from the shot ----
            double learnAt = Double.isNaN(lastShotDistance) ? shotDistance : lastShotDistance;
            if (gamepad2.dpadUpWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasShort(learnAt);
                lastLearn = String.format("SHORT at %.0f in -> +%.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad2.dpadDownWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasLong(learnAt);
                lastLearn = String.format("LONG at %.0f in -> -%.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad2.xWasPressed()) { table.save(); lastLearn = "table SAVED"; gamepad2.rumble(300); }
            if (gamepad2.backWasPressed()) { table.forgetSaved(); lastLearn = "table reset to defaults"; }

            if (locked && !wasLocked) gamepad1.rumble(150);
            if (!locked && wasLocked) gamepad1.rumble(600);
            wasLocked = locked;

            for (Gamepad g : new Gamepad[]{gamepad1, gamepad2}) {
                if (okToShoot && shooter.isAtSpeed()) g.setLedColor(0, 255, 0, Gamepad.LED_DURATION_CONTINUOUS);
                else if (tracker.hasTarget()) g.setLedColor(255, 200, 0, Gamepad.LED_DURATION_CONTINUOUS);
                else g.setLedColor(255, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
            }

            // ---- Telemetry ----
            String block = tracker.shotBlockReason();
            if (block == null && !turret.isSteadyOnTarget()) block = "not centered/steady yet";
            if (block == null && shooter.isSpinning() && !shooter.isAtSpeed()) block = "launcher spinning up";
            if (block == null && !shooter.isSpinning()) block = "launcher off (gamepad2 LT)";
            telemetry.addData("ALLIANCE", alliance);
            telemetry.addData("OK TO SHOOT", (okToShoot && shooter.isAtSpeed()) ? "YES" : "no - " + block);
            telemetry.addData("Shooting", shooting ? (force ? "FORCED" : "FIRING") : "no");
            telemetry.addData("Distance", Double.isNaN(distance) ? "unknown -> " + NO_DISTANCE_RPM + " RPM"
                    : String.format("%.0f in (%s)  shot dist %.0f  -> %.0f RPM", distance, distanceSource, shotDistance, targetRpm));
            shooter.addTelemetry(telemetry);
            telemetry.addData("Shot table", table.describe());
            if (!lastLearn.isEmpty()) telemetry.addData("Last change", lastLearn);
            telemetry.addData("Auto-tracking (Y)", turret.isTrackingEnabled() ? "ON" : "OFF");
            telemetry.addData("Aiming at", tracker.hasTarget() ? tracker.getTargetCell() + " cell" : "nothing");
            telemetry.addData("Up cell", tracker.getForcedUpCell() != null
                    ? tracker.getForcedUpCell() + " (forced, LB = auto)" : String.valueOf(tracker.getUpCell()));
            turret.addTelemetry(telemetry);
            tracker.addTelemetry(telemetry);
            motion.addTelemetry(telemetry);
            telemetry.update();
        }

        turret.stop();
        shooter.stop();
    }
}
