package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Drive-only version of drive.java: just the four mecanum wheels.

 */
@TeleOp(name = "drivetest")
public class drivetest extends LinearOpMode {

    private DcMotor rightFront, rightBack, leftBack, leftFront;

    // Turret: Axon servo in continuous mode ("turretspin" in the hub config)
    private CRServo turretSpin;
    private static final double TURRET_POWER = 0.3;      // nudge speed
    private static final double TURRET_NUDGE_SEC = 0.1;  // how long each tap spins (bigger = bigger step)
    private double turretDirection = 0;                  // -1 left, +1 right, 0 stopped
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private final ElapsedTime turretTimer = new ElapsedTime();

    // Intake: same motor/settings as old drive.java ("intakeMotor", reversed, full power)
    private DcMotor intakeMotor;
    private static final double INTAKE_SPEED = 1.0;
    private boolean intaking = false;
    private boolean lastRightBumper = false;

    // Feeder: goBILDA 1150 RPM motor ("feeder"). Runs slow while intaking so the
    // first ball rides up and sits under the gate; full speed during spin-up.
    private DcMotorEx feederMotor;
    private static final double FEEDER_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double FEEDER_INTAKE_RPM = 150;      // slow "stage the balls" speed (was 100, +50%)
    private static final double FEEDER_INTAKE_TICKS_PER_SEC = FEEDER_INTAKE_RPM * FEEDER_TICKS_PER_REV / 60.0;

    // Launcher ("launcher"): left trigger toggles spin-up. While spun up the launcher,
    // feeder and intake all run full speed; the gate (not built yet) holds the balls.
    private DcMotor launcherMotor;
    private static final double LAUNCHER_POWER = 1.0;
    private static final double SPINUP_FEEDER_POWER = 1.0;
    private static final double SPINUP_INTAKE_POWER = 1.0;
    private static final double SPINUP_TIME_SEC = 1.5;        // time to reach speed
    private boolean launching = false;
    private boolean lastLeftTrigger = false;
    private final ElapsedTime spinUpTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        turretSpin = hardwareMap.get(CRServo.class, "axon");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        feederMotor = hardwareMap.get(DcMotorEx.class, "feeder");
        feederMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        feederMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        feederMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needs encoder cable plugged in
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcherMotor = hardwareMap.get(DcMotor.class, "launcher");
        launcherMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down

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

            // Turret: each tap of dpad left/right spins it a small step, then stops
            boolean dpadLeft = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean dpadRight = gamepad1.dpad_right || gamepad2.dpad_right;
            if (dpadLeft && !lastDpadLeft) {
                turretDirection = -1;
                turretTimer.reset();
            } else if (dpadRight && !lastDpadRight) {
                turretDirection = 1;
                turretTimer.reset();
            }
            lastDpadLeft = dpadLeft;
            lastDpadRight = dpadRight;

            if (turretTimer.seconds() > TURRET_NUDGE_SEC) {
                turretDirection = 0; // step finished
            }
            double turretPower = turretDirection * TURRET_POWER;
            turretSpin.setPower(turretPower);

            // Intake: press right bumper to toggle
            if (gamepad1.right_bumper && !lastRightBumper) {
                intaking = !intaking;
                gamepad1.rumble(200);
            }
            lastRightBumper = gamepad1.right_bumper;

            // Launcher spin-up: press left trigger to toggle
            boolean leftTrigger = gamepad1.left_trigger > 0.5;
            if (leftTrigger && !lastLeftTrigger) {
                launching = !launching;
                if (launching) spinUpTimer.reset();
                gamepad1.rumble(200);
            }
            lastLeftTrigger = leftTrigger;

            boolean launcherReady = launching && spinUpTimer.seconds() >= SPINUP_TIME_SEC;

            // Work out what each motor should do, then set each one only once per loop
            // (setting a motor twice in one loop makes it stutter)
            double launcherPower = 0;
            double intakePower = 0;
            double feederPower = 0;
            boolean feederSlow = false; // true = run feeder at ~100 RPM

            if (launching) {
                // Everything full speed; gate holds the balls until we shoot
                launcherPower = LAUNCHER_POWER;
                feederPower = SPINUP_FEEDER_POWER;
                intakePower = SPINUP_INTAKE_POWER;
            } else if (intaking) {
                intakePower = INTAKE_SPEED;
                feederSlow = true;
            }

            // Test buttons (hold): run one motor on its own, overrides the above
            if (gamepad1.a) {
                launcherPower = LAUNCHER_POWER; // A = launcher only
            }
            if (gamepad1.b) {
                feederPower = SPINUP_FEEDER_POWER; // B = feeder only
                feederSlow = false;
            }

            launcherMotor.setPower(launcherPower);
            intakeMotor.setPower(intakePower);
            if (feederSlow) {
                feederMotor.setVelocity(FEEDER_INTAKE_TICKS_PER_SEC); // ~100 RPM
            } else {
                feederMotor.setPower(feederPower);
            }

            telemetry.addData("Test: launcher (A) / feeder (B)", (gamepad1.a ? "LAUNCHER " : "") + (gamepad1.b ? "FEEDER" : ""));
            telemetry.addData("Intaking", intaking);
            telemetry.addData("Launcher", launching ? (launcherReady ? "READY" : "SPINNING UP") : "OFF");
            telemetry.addData("Feeder RPM", feederMotor.getVelocity() * 60.0 / FEEDER_TICKS_PER_REV);
            telemetry.addData("Turret power", turretPower);
            telemetry.addData("Drive (y)", y);
            telemetry.addData("Strafe (x)", x);
            telemetry.addData("Turn (rz)", rz);
            telemetry.update();
        }
    }
}
