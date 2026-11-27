package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.RobotMotion;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.subsystems.BallFinder;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker;
import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

/**
 * The simplest turret test: drive around while the turret aims at the hive. No shooting.
 * Tune the aim live and copy the numbers into Turret.java.
 *
 *   Sticks             drive and turn
 *   A                  tracking on / off
 *   Dpad up / down     aim strength (SIMPLE_KP) up / down
 *   Bumpers            minimum push (SIMPLE_KS) up (right) / down (left)
 *   Dpad right / left  top speed (SIMPLE_MAX_POWER) up / down
 *
 * Tuning: turn the strength up until it reaches the tags quickly. If it swings past and back,
 * turn it down. If it stops short and twitches, lower the minimum push.
 */
@TeleOp(name = "TurretAimTest", group = "test")
public class TurretAimTest extends LinearOpMode {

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
        new BallFinder(hardwareMap, tracker.getLimelight());   // tilt the camera up to the tags
        RobotMotion motion = new RobotMotion(hardwareMap);
        Turret turret = new Turret(hardwareMap, "axon");
        Turret.SIMPLE_AIM = true;

        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            telemetry.addLine("Turret aim test. Point the turret straight forward.");
            telemetry.addLine("X for blue, B for red (also works after start).");
            telemetry.addLine();
            telemetry.addData("Looking at", (alliance == Alliance.RED ? "RED tags only (30-37)" : "BLUE tags only (38-45)"));
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED"
                    : tracker.hasTarget() ? "sees the hive" : "no tags in view");
            telemetry.update();
        }
        if (isStopRequested()) return;

        boolean tracking = true;
        while (opModeIsActive()) {
            // Alliance: X blue, B red, any time. Tags of the other alliance are ignored.
            if (gamepad1.xWasPressed()) { alliance = Alliance.BLUE; tracker.setAlliance(alliance); gamepad1.rumble(200); }
            if (gamepad1.bWasPressed()) { alliance = Alliance.RED; tracker.setAlliance(alliance); gamepad1.rumble(200); }

            double x = Math.pow(gamepad1.left_stick_x, 3);
            double y = -Math.pow(gamepad1.left_stick_y, 3);
            double turn = Math.pow(gamepad1.right_stick_x, 3);
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

            if (gamepad1.aWasPressed()) tracking = !tracking;
            if (gamepad1.dpadUpWasPressed()) Turret.SIMPLE_KP += 0.002;
            if (gamepad1.dpadDownWasPressed()) Turret.SIMPLE_KP = Math.max(0, Turret.SIMPLE_KP - 0.002);
            if (gamepad1.rightBumperWasPressed()) Turret.SIMPLE_KS += 0.01;
            if (gamepad1.leftBumperWasPressed()) Turret.SIMPLE_KS = Math.max(0, Turret.SIMPLE_KS - 0.01);
            if (gamepad1.dpadRightWasPressed()) Turret.SIMPLE_MAX_POWER = Math.min(1, Turret.SIMPLE_MAX_POWER + 0.05);
            if (gamepad1.dpadLeftWasPressed()) Turret.SIMPLE_MAX_POWER = Math.max(0.1, Turret.SIMPLE_MAX_POWER - 0.05);

            motion.update();
            tracker.update();
            // No tags: stay still instead of searching, so the test only shows the aiming.
            turret.setTrackingEnabled(tracking && tracker.hasTarget());
            turret.update(tracker, motion, 0);

            if (turret.safetyStop() != null) {
                telemetry.addLine("TURRET STOPPED: " + turret.safetyStop());
            } else if (!tracking) {
                telemetry.addLine("Tracking OFF. Press A to turn it on.");
            } else if (!tracker.hasTarget()) {
                telemetry.addLine("Tracking on, but NO TAGS in view.");
            } else {
                telemetry.addLine(turret.isSteadyOnTarget() ? "LOCKED ON." : "Tracking, turning to the tags.");
            }
            telemetry.addData("Looking at", (alliance == Alliance.RED ? "RED tags only (30-37)" : "BLUE tags only (38-45)") + ", X blue / B red");
            telemetry.addLine();
            if (tracker.hasTarget()) {
                double tx = tracker.getAimTx();
                telemetry.addData("Hive", "%.1f deg %s of the camera", Math.abs(tx), tx >= 0 ? "RIGHT" : "LEFT");
            } else {
                telemetry.addData("Hive", "not seen");
            }
            double ang = turret.getAngleDeg();
            telemetry.addData("Turret", "%.0f deg %s of forward, power %.2f", Math.abs(ang), ang >= 0 ? "left" : "right",
                    turret.getPower());
            double rate = motion.getYawRateDegPerSec();
            telemetry.addData("Robot", Math.abs(rate) < 10 ? "still" : (rate > 0 ? "turning LEFT" : "turning RIGHT"));
            telemetry.addLine();
            telemetry.addData("Strength (dpad up/down)", "%.3f", Turret.SIMPLE_KP);
            telemetry.addData("Min push (bumpers)", "%.2f", Turret.SIMPLE_KS);
            telemetry.addData("Top speed (dpad left/right)", "%.2f", Turret.SIMPLE_MAX_POWER);
            telemetry.addLine("Copy good numbers into Turret.java (SIMPLE_KP, SIMPLE_KS, SIMPLE_MAX_POWER).");
            telemetry.update();
        }
        turret.stop();
    }
}
