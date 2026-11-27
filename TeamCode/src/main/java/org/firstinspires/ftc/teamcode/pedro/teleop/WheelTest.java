package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Spins one drive wheel at a time so you can see which wheel each config name really drives.
 * Prop the robot up so the wheels are off the ground.
 *
 *   Hold Y   leftFront        Hold B   rightFront
 *   Hold X   leftBack         Hold A   rightBack
 *   Hold dpad right   all four in the strafe-right pattern
 *
 * Each wheel should spin forward (top of the wheel rolling toward the front of the robot).
 * Motor directions match drivetest.
 */
@TeleOp(name = "WheelTest", group = "test")
public class WheelTest extends LinearOpMode {

    public static double POWER = 0.3;

    @Override
    public void runOpMode() {
        DcMotor leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        DcMotor rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addLine("Wheel test is ready. Prop the robot up first.");
        telemetry.addLine();
        telemetry.addLine("Hold Y: left front.   Hold B: right front.");
        telemetry.addLine("Hold X: left back.    Hold A: right back.");
        telemetry.addLine("Hold dpad right: all four, strafe right.");
        telemetry.addLine();
        telemetry.addLine("Each wheel should spin forward, and it should be the wheel the button names.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double lf = 0, rf = 0, lb = 0, rb = 0;
            String spinning;
            if (gamepad1.dpad_right) {
                // Standard mecanum strafe right: left front and right back forward, the other two backward.
                lf = POWER; rb = POWER; rf = -POWER; lb = -POWER;
                spinning = "all four, strafe right";
            } else {
                if (gamepad1.y) lf = POWER;
                if (gamepad1.b) rf = POWER;
                if (gamepad1.x) lb = POWER;
                if (gamepad1.a) rb = POWER;
                spinning = (lf != 0 ? "left front " : "") + (rf != 0 ? "right front " : "")
                        + (lb != 0 ? "left back " : "") + (rb != 0 ? "right back" : "");
                if (spinning.isEmpty()) spinning = "nothing, hold a button";
            }
            leftFront.setPower(lf);
            rightFront.setPower(rf);
            leftBack.setPower(lb);
            rightBack.setPower(rb);

            telemetry.addData("Spinning", spinning.trim());
            if (gamepad1.dpad_right) {
                telemetry.addLine();
                telemetry.addLine("Should be: left front forward, right front backward,");
                telemetry.addLine("left back backward, right back forward.");
            }
            telemetry.update();
        }
    }
}
