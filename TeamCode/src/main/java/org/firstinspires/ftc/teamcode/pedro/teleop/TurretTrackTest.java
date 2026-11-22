package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.pedro.vision.HiveTracker.Alliance;

/**
 * Test: drive around and check the turret locks onto our alliance's HIVE tags.
 *
 * INIT (before PLAY):  X = BLUE alliance, B = RED alliance  (can also change during the run)
 *
 * Gamepad 1 during the run:
 *   Left stick      drive / strafe
 *   Right stick X   turn
 *   Y               auto-tracking on/off (starts ON)
 *   Dpad L/R (hold) manual turret override
 *   X / B           switch to BLUE / RED
 *
 * Controller light: GREEN = locked on the UP cell (OK to shoot)
 *                   YELLOW = locked on a cell but it's DOWN or tip state unknown (don't shoot)
 *                   RED = no tags (holding / searching)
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
        Turret turret = new Turret(hardwareMap, "axon");

        // ---- Pick alliance before start ----
        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update(); // lets you check the camera before PLAY

            telemetry.addLine("Press X for BLUE, B for RED");
            telemetry.addData("ALLIANCE", alliance);
            telemetry.addData("Tracking tags", alliance == Alliance.RED ? "30-37" : "38-45");
            tracker.addTelemetry(telemetry);
            telemetry.update();
        }

        while (opModeIsActive()) {
            // Drive
            double x = Math.pow(gamepad1.left_stick_x, 3);
            double y = -Math.pow(gamepad1.left_stick_y, 3);
            double turn = Math.pow(gamepad1.right_stick_x, 3);
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

            // Alliance + tracking toggles
            if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed()) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            if (gamepad1.yWasPressed()) turret.setTrackingEnabled(!turret.isTrackingEnabled());

            // Manual override
            double manual = 0;
            if (gamepad1.dpad_left) manual = -MANUAL_TURRET_POWER;
            else if (gamepad1.dpad_right) manual = MANUAL_TURRET_POWER;

            // Vision + turret
            tracker.update();
            turret.update(tracker, manual, turn);

            boolean okToShoot = tracker.isAimingAtUpCell() && turret.isOnTarget();

            if (okToShoot) {
                gamepad1.setLedColor(0, 255, 0, Gamepad.LED_DURATION_CONTINUOUS);
            } else if (tracker.hasTarget()) {
                gamepad1.setLedColor(255, 200, 0, Gamepad.LED_DURATION_CONTINUOUS);
            } else {
                gamepad1.setLedColor(255, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
            }

            telemetry.addData("ALLIANCE", alliance);
            telemetry.addData("Auto-tracking (Y)", turret.isTrackingEnabled() ? "ON" : "OFF");
            telemetry.addData("OK TO SHOOT", okToShoot ? "YES" : "no");
            telemetry.addData("Aiming at", tracker.hasTarget()
                    ? tracker.getTargetCell() + (tracker.isAimingAtUpCell() ? " (UP)" : " (not confirmed up)")
                    : "nothing");
            turret.addTelemetry(telemetry);
            tracker.addTelemetry(telemetry);
            telemetry.update();
        }

        turret.stop();
    }
}
