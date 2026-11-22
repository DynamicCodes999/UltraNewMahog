package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Drive-only version of drive.java: just the four mecanum wheels.

 */
@TeleOp(name = "drivetest")
public class drivetest extends LinearOpMode {

    private DcMotor rightFront, rightBack, leftBack, leftFront;

    // Turret: Axon servo in continuous mode ("turretspin" in the hub config)
    private CRServo turretSpin;
    private static final double TURRET_POWER = 0.7;      // nudge speed (was 0.3)
    private static final double TURRET_NUDGE_SEC = 0.3;  // how long each tap spins (was 0.1; bigger = bigger step)
    private double turretDirection = 0;                  // -1 left, +1 right, 0 stopped
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private final ElapsedTime turretTimer = new ElapsedTime();

    // Intake: same motor/settings as old drive.java ("intakeMotor", reversed, full power)
    private DcMotor intakeMotor;
    private static final double INTAKE_SPEED = 0.5;        // half speed (was 1.0)
    private static final double EJECT_POWER = 1.0; // intake + feeder reverse speed when ejecting
    private boolean intaking = false;
    private boolean lastRightBumper = false;

    // Feeder: goBILDA 1150 RPM motor ("feeder"). Runs slow while intaking so the
    // first ball rides up and sits under the gate; full speed during spin-up.
    private DcMotorEx feederMotor;
    private static final double FEEDER_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double FEEDER_INTAKE_RPM = 150;      // slow "stage the balls" speed (was 100, +50%)
    private static final double FEEDER_INTAKE_TICKS_PER_SEC = FEEDER_INTAKE_RPM * FEEDER_TICKS_PER_REV / 60.0;

    // Launcher ("launcher"): goBILDA 6000 RPM motor (5203 1:1, 28 ticks/rev), velocity control.
    // Left trigger toggles the launch sequence: launcher, feeder and intake all start
    // together (gate, not built yet, holds the balls).
    private DcMotorEx launcherMotor;
    private static final double LAUNCHER_TICKS_PER_REV = 28;  // goBILDA 6000 RPM
    private static final double LAUNCHER_TARGET_RPM = 2450;
    private static final double LAUNCHER_TOLERANCE_RPM = 150; // "at speed" window
    // PIDF for the launcher velocity loop. F = 32767 / max ticks/sec (6000 RPM = 2800 t/s) ~= 11.7
    // P was 10: too weak, launcher recovered slowly after each ball. Raise if still slow,
    // lower if the RPM oscillates/overshoots.
    private static final double LAUNCHER_P = 60.0;
    private static final double LAUNCHER_I = 0.0;
    private static final double LAUNCHER_D = 0.0;
    private static final double LAUNCHER_F = 11.7;
    private static final double SPINUP_FEEDER_POWER = 1.0;
    private static final double SPINUP_INTAKE_POWER = 0.5; // half speed (was 1.0)
    // Fast recovery: whenever the launcher is this far below target, give it full power
    // instead of waiting on the PIDF, so it gets back to speed between balls quicker.
    private static final double BOOST_BELOW_RPM = 100;
    private boolean launching = false;
    private boolean lastLeftTrigger = false;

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

        launcherMotor = hardwareMap.get(DcMotorEx.class, "launcher");
        launcherMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        launcherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needs encoder cable plugged in
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down
        launcherMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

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
                gamepad1.rumble(200);
            }
            lastLeftTrigger = leftTrigger;

            double launcherRpm = Math.abs(launcherMotor.getVelocity()) * 60.0 / LAUNCHER_TICKS_PER_REV;
            boolean launcherAtSpeed = Math.abs(launcherRpm - LAUNCHER_TARGET_RPM) < LAUNCHER_TOLERANCE_RPM;

            // Work out what each motor should do, then set each one only once per loop
            // (setting a motor twice in one loop makes it stutter)
            boolean launcherOn = false;
            double intakePower = 0;
            double feederPower = 0;
            boolean feederSlow = false; // true = run feeder at FEEDER_INTAKE_RPM

            if (launching) {
                // All three start at the same time and run continuously (no pausing)
                launcherOn = true;
                intakePower = SPINUP_INTAKE_POWER;
                feederPower = SPINUP_FEEDER_POWER;
            } else if (intaking) {
                intakePower = INTAKE_SPEED;
                feederSlow = true;
            }

            // Test buttons (hold): run one motor on its own, overrides the above
            if (gamepad1.a) {
                launcherOn = true; // A = launcher only
            }
            if (gamepad1.b) {
                feederPower = SPINUP_FEEDER_POWER; // B = feeder only
                feederSlow = false;
            }

            // Eject (hold left bumper): run intake + feeder backwards to spit out pollen.
            // Overrides everything else for those two motors.
            boolean ejecting = gamepad1.left_bumper;
            if (ejecting) {
                intakePower = -EJECT_POWER;
                feederPower = -EJECT_POWER;
                feederSlow = false;
            }

            boolean boosting = launcherOn && launcherRpm < LAUNCHER_TARGET_RPM - BOOST_BELOW_RPM;
            if (!launcherOn) {
                launcherMotor.setVelocity(0);
            } else if (boosting) {
                launcherMotor.setPower(1.0); // full power to recover speed fast after a ball
            } else {
                launcherMotor.setVelocity(LAUNCHER_TARGET_RPM * LAUNCHER_TICKS_PER_REV / 60.0); // PIDF hold
            }
            intakeMotor.setPower(intakePower);
            if (feederSlow) {
                feederMotor.setVelocity(FEEDER_INTAKE_TICKS_PER_SEC); // ~100 RPM
            } else {
                feederMotor.setPower(feederPower);
            }

            telemetry.addData("Test: launcher (A) / feeder (B)", (gamepad1.a ? "LAUNCHER " : "") + (gamepad1.b ? "FEEDER" : ""));
            telemetry.addData("Ejecting (LB)", ejecting);
            telemetry.addData("Intaking", intaking);
            telemetry.addData("Launcher", launching ? (launcherAtSpeed ? "AT SPEED" : "SPINNING UP") : "OFF");
            telemetry.addData("Launcher RPM", "%.0f / %.0f%s", launcherRpm, LAUNCHER_TARGET_RPM, boosting ? "  BOOST" : "");
            telemetry.addData("Feeder RPM", feederMotor.getVelocity() * 60.0 / FEEDER_TICKS_PER_REV);
            telemetry.addData("Turret power", turretPower);
            telemetry.addData("Drive (y)", y);
            telemetry.addData("Strafe (x)", x);
            telemetry.addData("Turn (rz)", rz);
            telemetry.update();
        }
    }
}
