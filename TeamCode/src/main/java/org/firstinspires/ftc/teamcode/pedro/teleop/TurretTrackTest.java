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
 * In INIT: X for blue, B for red. The turret has to face straight forward when you press INIT,
 * unless an auto just ran.
 *
 *   Left stick       drive and strafe       Right stick X   turn
 *   Dpad left/right  move the turret by hand (tracking takes over when you let go)
 *   Right bumper     intake on/off
 *   Left bumper      hold to eject
 *   Left trigger     launcher on/off (speed follows the distance)
 *   Right trigger    hold to shoot (waits until it's safe and at speed, then fires everything)
 *   Y                hold to force a shot (skips the safety checks)
 *   Dpad up/down     last shot was short/long (changes the RPM at that distance)
 *   A                save the shot table
 *
 * Gamepad light: green is ready to shoot, yellow sees our hive, red sees no tags.
 */
@TeleOp(name = "TurretTrackTest", group = "test")
public class TurretTrackTest extends LinearOpMode {

    static final double MANUAL_TURRET_POWER = 0.5;

    /** Seconds the ball is in the air, to correct the distance while driving toward or away. */
    static final double BALL_FLIGHT_SEC = 0.35;
    /** RPM when the distance to the hive is unknown. */
    static final double NO_DISTANCE_RPM = 2450;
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

            telemetry.addLine("Turret track test is ready. X for blue, B for red (also works after start).");
            telemetry.addLine(fromAuto ? "Starting where the auto ended. Don't move the turret by hand."
                    : "Point the turret straight forward.");
            telemetry.addLine();
            telemetry.addData("Looking at", (alliance == Alliance.RED ? "RED tags only (30-37)" : "BLUE tags only (38-45)"));
            telemetry.addData("Turret encoder", turret.hasEncoder() ? "found, direction gets checked as it moves" : "NOT FOUND, angles are guesses");
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED"
                    : tracker.hasTarget() ? "sees the " + tracker.getTargetCell() + " cell" : "no tags in view");
            telemetry.addData("Heading from", motion.headingSource());
            telemetry.update();
        }

        FieldMap map = new FieldMap(alliance);
        // With the auto's field position, the turret can aim at our hive from odometry right away.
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
                shooting = okToShoot && shooter.isAtSpeed();   // start only when everything is ready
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
                lastLearn = String.format(java.util.Locale.US, "short from %.0f in, added %.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad1.dpadDownWasPressed() && !Double.isNaN(learnAt)) {
                table.shotWasLong(learnAt);
                lastLearn = String.format(java.util.Locale.US, "long from %.0f in, took off %.0f RPM", learnAt, ShotTable.STEP_RPM);
            }
            if (gamepad1.aWasPressed()) { table.save(); lastLearn = "table saved"; gamepad1.rumble(300); }

            if (locked && !wasLocked) gamepad1.rumble(150);
            if (!locked && wasLocked) gamepad1.rumble(600);
            wasLocked = locked;

            if (okToShoot && shooter.isAtSpeed()) gamepad1.setLedColor(0, 255, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else if (tracker.hasTarget()) gamepad1.setLedColor(255, 200, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else gamepad1.setLedColor(255, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);

            // ---- Telemetry ----
            String block = tracker.shotBlockReason();
            if (block == null && !turret.isSteadyOnTarget()) block = "not centered and steady yet";
            if (block == null && shooter.isSpinning() && !shooter.isAtSpeed()) block = "launcher spinning up";
            if (block == null && !shooter.isSpinning()) block = "launcher off (LT)";
            if (turret.safetyStop() != null) telemetry.addLine("TURRET STOPPED: " + turret.safetyStop());
            if (turret.encoderNote() != null) telemetry.addLine(turret.encoderNote());
            else if (turret.atRangeLimit()) telemetry.addLine("Turret is at the end of its range.");
            telemetry.addData("Looking at", (alliance == Alliance.RED ? "RED tags only (30-37)" : "BLUE tags only (38-45)") + ", X blue / B red");
            telemetry.addData("Turret", "%s, at %.0f deg, %.1f deg off, encoder %s", turretWord(turret.getState()),
                    turret.getAngleDeg(), turret.getErrorDeg(), turret.encoderDirection());
            telemetry.addData("Camera", tracker.hasTarget() ? tracker.getTargetCell() + " cell (" + tracker.getUpCell() + " is up)" : "no tags");
            telemetry.addData("Aim", tracker.hasTarget()
                    ? String.format(java.util.Locale.US, "camera %.1f deg (this frame %.1f), %d tags, turret power %.2f",
                        tracker.getAimTx(), tracker.getRawTx(), tracker.getTargetTagCount(), turret.getPower())
                    : String.format(java.util.Locale.US, "no tags, turret power %.2f", turret.getPower()));
            telemetry.addData("Robot turning", "%.0f deg/s (%s)", motion.getYawRateDegPerSec(), motion.headingSource());
            telemetry.addLine();
            telemetry.addData("Shoot", shooting ? (force ? "forced" : "firing")
                    : (okToShoot && shooter.isAtSpeed()) ? "ready" : "not ready, " + block);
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
