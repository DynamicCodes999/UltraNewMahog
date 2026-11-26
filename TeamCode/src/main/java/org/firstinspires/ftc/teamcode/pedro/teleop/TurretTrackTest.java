package org.firstinspires.ftc.teamcode.pedro.teleop;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.RobotMotion;
import org.firstinspires.ftc.teamcode.pedro.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

/**
 * Test: drive around, the turret locks onto our alliance's HIVE, and shoot.
 * Everything is on GAMEPAD 1.
 *
 * INIT:  X = BLUE, B = RED. Turret must face straight forward when you press INIT.
 *
 *   Left stick       drive / strafe          Right stick X   turn
 *   Dpad L/R (hold)  move turret by hand (auto-tracking takes over when you let go)
 *   Right bumper     intake on/off
 *   Left bumper      hold = eject
 *   Left trigger     launcher spin-up on/off (speed set automatically from distance)
 *   Right trigger    hold = SHOOT (waits until OK to shoot + at speed, then fires everything)
 *   Y                hold = FORCE shoot (skips the safety checks)
 *   Dpad UP / DOWN   last shot was SHORT / LONG (adjusts RPM at that distance)
 *   A                save the shot table
 *
 * Light: GREEN = OK to shoot and at speed, YELLOW = sees our hive, RED = no tags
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

        // Start where the auto ended (not 0,0,0) if an auto just ran. Used once, then forgotten.
        boolean fromAuto = PoseStorage.isFresh();
        double autoAgeSec = PoseStorage.ageSec();
        if (fromAuto) {
            turret.startFrom(PoseStorage.turretAngleDeg);   // turret is NOT forward after an auto
            motion.setPose(PoseStorage.lastPose);
            PoseStorage.consume();
        }

        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            motion.update();

            telemetry.addLine(fromAuto
                    ? "Press X for BLUE, B for RED. Picked up from the auto: don't move the turret by hand."
                    : "Press X for BLUE, B for RED. Turret must face straight forward.");
            telemetry.addData("Start position", fromAuto
                    ? String.format("from the AUTO (%.0f s ago): x %.1f y %.1f h %.0f", autoAgeSec,
                        PoseStorage.lastPose.x(), PoseStorage.lastPose.y(), Math.toDegrees(PoseStorage.lastPose.heading()))
                    : "no auto just ran: starting at 0,0 (odometry aiming waits for the camera)");
            telemetry.addData("ALLIANCE", "%s (tags %s)", alliance, alliance == Alliance.RED ? "30-37" : "38-45");
            telemetry.addData("Turret encoder", turret.hasEncoder()
                    ? "found" : "not found: using ESTIMATED angle for wire protection");
            turret.addTelemetry(telemetry);
            tracker.addTelemetry(telemetry);
            motion.addTelemetry(telemetry);
            telemetry.addData("Shot table", (table.isLoadedFromFile() ? "(saved) " : "(defaults) ") + table.describe());
            telemetry.update();
        }

        FieldMap map = new FieldMap(alliance);
        TagPoseFix tagFix = new TagPoseFix(map);
        // Field-correct pose from the auto: the turret can aim at our hive by odometry right away
        if (fromAuto && motion.hasOdometry()) {
            double[] hive = map.hiveCenter();
            turret.setHiveFieldPosition(hive[0], hive[1]);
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

            double manual = 0;
            if (gamepad1.dpad_left) manual = -MANUAL_TURRET_POWER;
            else if (gamepad1.dpad_right) manual = MANUAL_TURRET_POWER;

            // ---- Sense + aim ----
            motion.update();
            tracker.update();
            turret.update(tracker, motion, manual);
            // AprilTag position fix: only with a field-correct start (auto), while standing still
            if (fromAuto) {
                tagFix.update(tracker, turret, motion.getPose(), motion.getSpeedInPerSec(), motion.getYawRateDegPerSec());
                com.pedropathing.math.Pose fixed = tagFix.takeFix(motion.getPose());
                if (fixed != null) motion.setPose(fixed);
            }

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

            // ---- Shooter ----
            if (gamepad1.rightBumperWasPressed()) shooter.setIntaking(!shooter.isIntaking());
            if (gamepad1.leftTriggerWasPressed()) shooter.setSpinning(!shooter.isSpinning());
            shooter.setEjecting(gamepad1.left_bumper);
            boolean force = gamepad1.y;
            if (force) shooter.setSpinning(true);

            boolean triggerHeld = gamepad1.right_trigger > 0.5;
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
            if (gamepad1.dpadUpWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasShort(learnAt);
                lastLearn = String.format("SHORT at %.0f in -> +%.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad1.dpadDownWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasLong(learnAt);
                lastLearn = String.format("LONG at %.0f in -> -%.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad1.aWasPressed()) { table.save(); lastLearn = "table SAVED"; gamepad1.rumble(300); }

            if (locked && !wasLocked) gamepad1.rumble(150);
            if (!locked && wasLocked) gamepad1.rumble(600);
            wasLocked = locked;

            if (okToShoot && shooter.isAtSpeed()) gamepad1.setLedColor(0, 255, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else if (tracker.hasTarget()) gamepad1.setLedColor(255, 200, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else gamepad1.setLedColor(255, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);

            // ---- Telemetry ----
            String block = tracker.shotBlockReason();
            if (block == null && !turret.isSteadyOnTarget()) block = "not centered/steady yet";
            if (block == null && shooter.isSpinning() && !shooter.isAtSpeed()) block = "launcher spinning up";
            if (block == null && !shooter.isSpinning()) block = "launcher off (LT)";
            telemetry.addData("ALLIANCE", alliance);
            telemetry.addData("OK TO SHOOT", (okToShoot && shooter.isAtSpeed()) ? "YES" : "no - " + block);
            telemetry.addData("Shooting", shooting ? (force ? "FORCED" : "FIRING") : "no");
            telemetry.addData("Distance", Double.isNaN(distance) ? "unknown -> " + NO_DISTANCE_RPM + " RPM"
                    : String.format("%.0f in (%s)  shot dist %.0f  -> %.0f RPM", distance, distanceSource, shotDistance, targetRpm));
            shooter.addTelemetry(telemetry);
            telemetry.addData("Shot table", table.describe());
            if (!lastLearn.isEmpty()) telemetry.addData("Last change", lastLearn);
            telemetry.addData("Aiming at", tracker.hasTarget() ? tracker.getTargetCell() + " cell" : "nothing");
            telemetry.addData("Up cell", tracker.getUpCell());
            turret.addTelemetry(telemetry);
            tracker.addTelemetry(telemetry);
            motion.addTelemetry(telemetry);
            if (fromAuto) tagFix.addTelemetry(telemetry);
            telemetry.update();
        }

        turret.stop();
        shooter.stop();
    }
}
