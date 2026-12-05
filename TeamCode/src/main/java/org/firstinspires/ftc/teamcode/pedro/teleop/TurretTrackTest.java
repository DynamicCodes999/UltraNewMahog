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
 * Drive around while the turret locks onto our hive, and shoot. Everything is on gamepad 1.
 *
 * The one turret test. Point the turret straight forward, pick red or blue, press start. The
 * turret aims at the hive. For the first few seconds it aims gently with the camera only while
 * it checks its encoder against the camera, then it switches to the faster encoder aim.
 *
 *   Left stick       drive and strafe       Right stick X   turn
 *   X / B            blue / red tags (any time)
 *   A                turret tracking on / off
 *   Dpad left/right  move the turret by hand (tracking takes over when you let go)
 *   Right bumper     intake on/off
 *   Left bumper      hold to eject
 *   Left trigger     launcher on/off (speed follows the distance)
 *   Right trigger    hold to shoot (waits until it's safe and at speed, then fires everything)
 *   Y                hold to force a shot (skips the safety checks)
 *   Dpad up/down     last shot was short/long (changes the RPM at that distance, saved right away)
 *
 * Gamepad light: green is ready to shoot, yellow sees our hive, red sees no tags.
 */
@TeleOp(name = "TurretTrackTest", group = "test")
public class TurretTrackTest extends LinearOpMode {

    static final double MANUAL_TURRET_POWER = 0.5;

    /** Seconds the ball is in the air, to correct the distance while driving toward or away. */
    static final double BALL_FLIGHT_SEC = 0.35;
    /** RPM when the distance to the hive is unknown. */
    static final double NO_DISTANCE_RPM = 2250;   // was 2450
    /** Keep using the last camera distance this long after the tags drop out. */
    static final double HOLD_DISTANCE_SEC = 2.0;

    private static String turretWord(Turret.State s) {
        switch (s) {
            case LOCKED: return "locked on";
            case COAST: return "lost the tags, coasting";
            case ODOMETRY: return "aiming from odometry";
            case HOLD: return "holding";
            case SEARCH: return "searching";
            case MANUAL: return "moved by hand";
            default: return "off";
        }
    }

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
        new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags, if the tilt is set up
        RobotMotion motion = new RobotMotion(hardwareMap);
        // Pedro (inside RobotMotion) sets the drive motors to FLOAT, so set BRAKE again after it.
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        Turret turret = new Turret(hardwareMap, "axon");
        Shooter shooter = new Shooter(hardwareMap);
        ShotTable table = new ShotTable();

        // If an auto just ran, start where it ended instead of at (0, 0, 0). This is used once.
        boolean fromAuto = PoseStorage.isFresh();
        double autoAgeSec = PoseStorage.ageSec();
        if (fromAuto) {
            turret.startFrom(PoseStorage.turretAngleDeg);   // the turret isn't forward after an auto
            motion.setPose(PoseStorage.lastPose);
            PoseStorage.consume();
        }

        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            motion.update();

            telemetry.addLine(fromAuto ? "Starting where the auto ended. Don't move the turret by hand."
                    : "Point the turret straight forward, then press start.");
            telemetry.addLine();
            telemetry.addData("Tags", (alliance == Alliance.RED ? "RED (30-37)" : "BLUE (38-45)") + ". X blue, B red");
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED"
                    : tracker.hasTarget() ? "sees the hive" : "no tags in view");
            telemetry.update();
        }

        FieldMap map = new FieldMap(alliance);
        // With the auto's field position, the turret can aim at our hive from odometry right away.
        if (fromAuto && motion.hasOdometry()) {
            double[] hive = map.hiveCenter();
            turret.setHiveFieldPosition(hive[0], hive[1]);
        }

        boolean wasLocked = false;
        boolean tracking = true;
        double distance = Double.NaN;          // smoothed horizontal distance to the target cell
        String distanceSource = "none";
        ElapsedTime sinceCameraDistance = new ElapsedTime();
        double lastShotDistance = Double.NaN;  // distance when the last volley started
        boolean shooting = false;
        String lastLearn = "";

        while (opModeIsActive()) {
            // ---- Alliance: X blue, B red, any time. Tags of the other alliance are ignored. ----
            if (gamepad1.xWasPressed() && alliance != Alliance.BLUE) alliance = Alliance.BLUE;
            else if (gamepad1.bWasPressed() && alliance != Alliance.RED) alliance = Alliance.RED;
            if (alliance != map.alliance()) {
                tracker.setAlliance(alliance);
                map = new FieldMap(alliance);
                double[] hive = map.hiveCenter();
                turret.setHiveFieldPosition(hive[0], hive[1]);
                gamepad1.rumble(200);
            }

            // ---- Drive ----
            double x = Math.pow(gamepad1.left_stick_x, 3);
            double y = -Math.pow(gamepad1.left_stick_y, 3);
            double turn = Math.pow(gamepad1.right_stick_x, 3);
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

            if (gamepad1.aWasPressed()) tracking = !tracking;
            turret.setTrackingEnabled(tracking);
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
            // Driving toward the hive while the ball is in the air makes it land as if shot from closer.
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
                shooting = okToShoot && shooter.isReadyToFeed();   // start only when everything is ready
            } else if (hiveUnsafe) {
                shooting = false;                              // tipping, or aiming at the down cell
            }                                                  // otherwise keep firing without pausing
            if (shooting && !shooter.isFeeding()) lastShotDistance = shotDistance;
            shooter.setFeeding(shooting);
            shooter.setTargetRpm(targetRpm);
            shooter.update();

            // ---- Learn from the shot ----
            double learnAt = Double.isNaN(lastShotDistance) ? shotDistance : lastShotDistance;
            if (gamepad1.dpadUpWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasShort(learnAt);
                table.save();
                lastLearn = String.format(java.util.Locale.US, "short from %.0f in, added %.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad1.dpadDownWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasLong(learnAt);
                table.save();
                lastLearn = String.format(java.util.Locale.US, "long from %.0f in, took off %.0f RPM", learnAt, ShotTable.STEP_RPM);
            }

            if (locked && !wasLocked) gamepad1.rumble(150);
            if (!locked && wasLocked) gamepad1.rumble(600);
            wasLocked = locked;

            if (okToShoot && shooter.isReadyToFeed()) gamepad1.setLedColor(0, 255, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else if (tracker.hasTarget()) gamepad1.setLedColor(255, 200, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else gamepad1.setLedColor(255, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);

            // ---- Telemetry ----
            String block = tracker.shotBlockReason();
            if (block == null && !turret.isSteadyOnTarget()) block = "not centered and steady yet";
            if (block == null && shooter.isSpinning() && !shooter.isReadyToFeed()) block = "launcher spinning up";
            if (block == null && !shooter.isSpinning()) block = "launcher off (LT)";
            // One status line first, in plain words.
            String status;
            if (turret.safetyStop() != null) status = "TURRET STOPPED: " + turret.safetyStop();
            else if (!tracking) status = "Tracking OFF. Press A to turn it on.";
            else if (!tracker.hasTarget()) status = "NO TAGS in view. Holding still.";
            else if (turret.isSteadyOnTarget()) status = "LOCKED ON.";
            else if (turret.atRangeLimit()) status = "Hive is past the turret's range.";
            else status = "Turning to the tags.";
            telemetry.addLine(status);
            if (turret.encoderNote() != null) telemetry.addLine(turret.encoderNote());
            telemetry.addLine();
            if (tracker.hasTarget()) {
                double tx = tracker.getAimTx();
                telemetry.addData("Hive", "%.1f deg %s of the camera", Math.abs(tx), tx >= 0 ? "RIGHT" : "LEFT");
            } else {
                telemetry.addData("Hive", "not seen");
            }
            double ang = turret.getAngleDeg();
            telemetry.addData("Turret", "%.0f deg %s of forward, power %.2f, %.0f deg/s, encoder %s", Math.abs(ang), ang >= 0 ? "left" : "right",
                    turret.getPower(), turret.getSpeedDegPerSec(), turret.encoderDirection());
            telemetry.addData("Tags", (alliance == Alliance.RED ? "RED" : "BLUE") + ". X blue, B red. A tracking on/off");
            telemetry.addLine();
            telemetry.addData("Shoot", shooting ? (force ? "forced" : "firing")
                    : (okToShoot && shooter.isReadyToFeed()) ? "ready" : "not ready, " + block);
            telemetry.addData("Launcher", "%s, %.0f of %.0f RPM", !shooter.isSpinning() ? "off (LT)" : shooter.isAtSpeed() ? "at speed" : "spinning up",
                    shooter.getLauncherRpm(), targetRpm);
            telemetry.addData("Distance", Double.isNaN(distance) ? "unknown" : String.format(java.util.Locale.US, "%.0f in", distance));
            if (!lastLearn.isEmpty()) telemetry.addData("Last change", lastLearn);
            telemetry.update();
        }

        turret.stop();
        shooter.stop();
    }
}
