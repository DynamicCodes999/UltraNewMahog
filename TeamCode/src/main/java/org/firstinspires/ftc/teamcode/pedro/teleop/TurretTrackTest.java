package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.MecanumMix;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.RobotMotion;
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
 * Light: GREEN = OK to shoot (up cell, fresh, not tipping, centered & steady)
 *        YELLOW = sees our hive but not OK (reason on screen)
 *        RED = no tags
 * Rumble: short = lock gained, long = lock lost
 */
@TeleOp(name = "TurretTrackTest", group = "test")
public class TurretTrackTest extends LinearOpMode {

    static final double MANUAL_TURRET_POWER = 0.5;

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
            telemetry.update();
        }

        boolean wasLocked = false;

        while (opModeIsActive()) {
            // ---- Drive ----
            double x = Math.pow(gamepad1.left_stick_x, 3);
            double y = -Math.pow(gamepad1.left_stick_y, 3);
            double turn = Math.pow(gamepad1.right_stick_x, 3);
            double[] wheels = MecanumMix.powers(y, x, turn); // same strafe pattern as drivetest
            leftFront.setPower(wheels[0]);
            leftBack.setPower(wheels[1]);
            rightFront.setPower(wheels[2]);
            rightBack.setPower(wheels[3]);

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

            if (locked && !wasLocked) gamepad1.rumble(150);
            if (!locked && wasLocked) gamepad1.rumble(600);
            wasLocked = locked;

            if (okToShoot) gamepad1.setLedColor(0, 255, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else if (tracker.hasTarget()) gamepad1.setLedColor(255, 200, 0, Gamepad.LED_DURATION_CONTINUOUS);
            else gamepad1.setLedColor(255, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);

            // ---- Telemetry ----
            String block = tracker.shotBlockReason();
            if (block == null && !turret.isSteadyOnTarget()) block = "not centered/steady yet";
            telemetry.addData("ALLIANCE", alliance);
            telemetry.addData("OK TO SHOOT", okToShoot ? "YES" : "no - " + block);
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
    }
}
