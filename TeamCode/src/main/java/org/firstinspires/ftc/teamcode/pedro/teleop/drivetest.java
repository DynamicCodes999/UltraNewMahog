package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Test teleop (gamepad 1):
 *   Sticks        drive / strafe / turn
 *   Dpad L/R      spin turret (hold)
 *   Right bumper  intake on/off (feeder runs slow to stage balls)
 *   Left trigger  launcher spin-up on/off (launcher, feeder, intake full speed)
 */
@TeleOp(name = "drivetest")
public class drivetest extends LinearOpMode {

    static final double TURRET_POWER = 0.5;
    static final double FEEDER_SLOW_RPM = 100;
    static final double SPINUP_SECONDS = 1.5;

    @Override
    public void runOpMode() {
        DcMotor leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        CRServo turret = hardwareMap.get(CRServo.class, "turretspin");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotorEx feeder = hardwareMap.get(DcMotorEx.class, "feeder"); // needs encoder cable
        DcMotor launcher = hardwareMap.get(DcMotor.class, "launcher");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack, feeder}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        feeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        boolean intaking = false;
        boolean launching = false;
        ElapsedTime spinUpTimer = new ElapsedTime();

        waitForStart();

        while (opModeIsActive()) {
            // Drive
            double x = Math.pow(gamepad1.left_stick_x, 3);
            double y = -Math.pow(gamepad1.left_stick_y, 3);
            double turn = Math.pow(gamepad1.right_stick_x, 3);
            leftFront.setPower(y + x + turn);
            leftBack.setPower(y - x + turn);
            rightFront.setPower(y - x - turn);
            rightBack.setPower(y + x - turn);

            // Turret
            if (gamepad1.dpad_left) turret.setPower(-TURRET_POWER);
            else if (gamepad1.dpad_right) turret.setPower(TURRET_POWER);
            else turret.setPower(0);

            // Toggles
            if (gamepad1.rightBumperWasPressed()) intaking = !intaking;
            if (gamepad1.leftTriggerWasPressed()) {
                launching = !launching;
                spinUpTimer.reset();
            }

            // Intake / feeder / launcher
            if (launching) {
                launcher.setPower(1);
                feeder.setPower(1);
                intake.setPower(1);
            } else if (intaking) {
                launcher.setPower(0);
                feeder.setVelocity(FEEDER_SLOW_RPM * 6, AngleUnit.DEGREES); // RPM -> deg/sec
                intake.setPower(1);
            } else {
                launcher.setPower(0);
                feeder.setPower(0);
                intake.setPower(0);
            }

            boolean ready = launching && spinUpTimer.seconds() > SPINUP_SECONDS;
            telemetry.addData("Intaking", intaking);
            telemetry.addData("Launcher", ready ? "READY" : launching ? "SPINNING UP" : "OFF");
            telemetry.addData("Feeder RPM", feeder.getVelocity(AngleUnit.DEGREES) / 6);
            telemetry.update();
        }
    }
}
