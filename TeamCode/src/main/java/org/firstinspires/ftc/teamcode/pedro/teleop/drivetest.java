package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Drive-only version of drive.java: just the four mecanum wheels.

 */
@TeleOp(name = "drivetest")
public class drivetest extends LinearOpMode {

    private DcMotor rightFront, rightBack, leftBack, leftFront;

    // Turret: Axon servo in continuous mode ("turretspin" in the hub config)
    private CRServo turretSpin;
    private static final double TURRET_POWER = 0.5; // raise/lower to change turret speed

    @Override
    public void runOpMode() {
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        turretSpin = hardwareMap.get(CRServo.class, "turretspin");

        leftBack.setDirection(DcMotor.Direction.REVERSE);
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double x = Math.pow(gamepad1.left_stick_x, 3);   // strafe
            double y = -Math.pow(gamepad1.left_stick_y, 3);  // forward / back
            double rz = Math.pow(gamepad1.right_stick_x, 3); // turn

            leftBack.setPower((y - x) + rz);
            leftFront.setPower(y + x + rz);
            rightBack.setPower((y + x) - rz);
            rightFront.setPower((y - x) - rz);

            // Turret: hold dpad left/right (either gamepad) to spin, release to stop
            double turretPower = 0;
            if (gamepad1.dpad_left || gamepad2.dpad_left) {
                turretPower = -TURRET_POWER;
            } else if (gamepad1.dpad_right || gamepad2.dpad_right) {
                turretPower = TURRET_POWER;
            }
            turretSpin.setPower(turretPower);

            telemetry.addData("Turret power", turretPower);
            telemetry.addData("Drive (y)", y);
            telemetry.addData("Strafe (x)", x);
            telemetry.addData("Turn (rz)", rz);
            telemetry.update();
        }
    }
}
