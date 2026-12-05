package org.firstinspires.ftc.teamcode.pedro.teleop;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Mechanism test teleop (gamepad 1):
 *   Before start       X blue, B red (which hive's tags to track)
 *   Sticks             drive / strafe / turn
 *   Turret             tracks our hive by itself with the Limelight (like drive). No tags:
 *                      it faces forward. Hold dpad L/R to move it by hand; tracking takes over
 *                      again when the tags come back.
 *   Launcher speed     follows the camera distance to the hive (ShotTable, same as drive)
 *   Dpad up            last shot fell SHORT: +50 RPM at that distance (saved, drive uses it too)
 *   Right trigger      last shot went LONG: -50 RPM at that distance (saved)
 *   Right bumper       intake toggle (intake only, feeder off)
 *   Left trigger       press ONCE to shoot: launcher spins up, gate opens 2 s after it's at
 *                      speed, stays open until no ball has gone out for 1.5 s (2 to 5 s in all),
 *                      then closes and everything stops. Press again to stop early.
 *   Y (tap)            gate open / closed (manual test)
 *   Hold X             intake only
 *   Hold B             feeder only
 *   Hold A             launcher only
 *   Hold left bumper   eject ("poop"): intake + feeder backwards
 */
@TeleOp(name = "drivetest")
public class drivetest extends LinearOpMode {

    private DcMotor rightFront, rightBack, leftBack, leftFront;

    // Turret ("axon") aims itself at our hive, same code as drive. Dpad L/R moves it by hand.
    private static final double MANUAL_TURRET_POWER = 0.5;
    // Launcher speed from the distance to the hive (same numbers as drive)
    private static final double BALL_FLIGHT_SEC = 0.35;    // corrects the distance while driving toward or away
    private static final double NO_DISTANCE_RPM = 2250;    // hive not seen (was 2450)
    private static final double HOLD_DISTANCE_SEC = 2.0;   // keep the last camera distance this long
    private double targetRpm = NO_DISTANCE_RPM;
    private boolean lastDpadUp = false;
    private boolean lastRightTrigger = false;

    // Intake: goBILDA 1150 RPM motor ("intake"), forward (was reversed before the hub swap), speed-controlled (needs encoder cable)
    private DcMotorEx intakeMotor;
    private static final double INTAKE_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double INTAKE_RPM = 500;             // intake speed (was 350)
    private static final double INTAKE_TICKS_PER_SEC = INTAKE_RPM * INTAKE_TICKS_PER_REV / 60.0;
    private static final double INTAKE_SPEED = 1.0;           // 1.0 = run at INTAKE_RPM
    // Eject ("poop"): intake + feeder backwards at the same speed as the intake
    private static final double EJECT_POWER = 1.0;            // 1.0 = INTAKE_RPM in reverse
    private boolean intaking = false;
    private boolean lastRightBumper = false;

    // Feeder: goBILDA 1150 RPM motor ("feeder"). Off while intaking. In the launch sequence it runs
    // slow to stage the balls under the gate, then full speed once the gate opens.
    private DcMotorEx feederMotor;
    private static final double FEEDER_TICKS_PER_REV = 145.1; // goBILDA 5203 1150 RPM
    private static final double FEEDER_INTAKE_RPM = 225;      // "stage the balls" speed (was 150, before that 100)
    private static final double FEEDER_INTAKE_TICKS_PER_SEC = FEEDER_INTAKE_RPM * FEEDER_TICKS_PER_REV / 60.0;

    // Launcher ("launcher"): goBILDA 6000 RPM motor (5203 1:1, 28 ticks/rev), velocity control.
    // Left trigger toggles the launch sequence: launcher, feeder and intake all start
    // together while the gate is closed; the gate opens once the launcher is at speed.
    private DcMotorEx launcherMotor;
    private static final double LAUNCHER_TICKS_PER_REV = 28;  // goBILDA 6000 RPM
    private static final double LAUNCHER_TOLERANCE_RPM = 150; // "at speed" window
    // PIDF for the launcher velocity loop. F = 32767 / max ticks/sec (6000 RPM = 2800 t/s) ~= 11.7
    // P was 10: too weak, launcher recovered slowly after each ball. Raise if still slow,
    // lower if the RPM oscillates/overshoots.
    // private static final double LAUNCHER_P = 14.0; // old (65.0 before that : 11/27/26)
    // private static final double LAUNCHER_D = 0.0;  // old
    private static final double LAUNCHER_P = 7.0;  // 12/4/26
    private static final double LAUNCHER_I = 0.0;
    private static final double LAUNCHER_D = 1.0;  // 12/4/26
    private static final double LAUNCHER_F = 11.7; // unchanged (11.7 : 11/27/26)
    private static final double SPINUP_FEEDER_POWER = 1.0;
    private static final double SPINUP_INTAKE_POWER = 1.0; // 1.0 = INTAKE_RPM
    // Fast recovery: whenever the launcher is this far below target, give it full power
    // instead of waiting on the PIDF, so it gets back to speed between balls quicker.
    private static final double BOOST_BELOW_RPM = 100;
    private boolean launching = false;
    private boolean lastLeftTrigger = false;


    private Servo gate;                                        // null if not in the config
    private static final double GATE_CLOSED_POS = 0.2;      //  0.2 : 11/29/26
    private static final double GATE_OPEN_POS = 0.13;       // 0.1 : 11/29/26
    private static final int GATE_AT_SPEED_LOOPS = 3;
    private static final double GATE_EXTRA_WAIT_SEC = 2.0;
    private static final double GATE_CLOSE_DELAY_SEC = 1.5;
    private static final double GATE_MIN_OPEN_SEC = 2.0;
    private static final double GATE_MAX_OPEN_SEC = 5.0;
    private static final double BALL_DIP_RPM = 150;            // launcher this far below target = a ball went out
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private final ElapsedTime openTimer = new ElapsedTime();
    private final ElapsedTime lastBallTimer = new ElapsedTime();
    private boolean wasDip = false;
    private int ballsOut = 0;
    private boolean gateOpen = false;
    private boolean gateOpenedThisLaunch = false;              // auto-open happens once per launch
    private int atSpeedLoops = 0;
    private boolean lastY = false;
    private Plow plow;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() {
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        HiveTracker.Alliance alliance = PoseStorage.alliance != null ? PoseStorage.alliance : HiveTracker.Alliance.RED;
        HiveTracker tracker = new HiveTracker(hardwareMap, alliance);
        new BallFinder(hardwareMap, tracker.getLimelight());   // tilts the camera up to the tags, if the tilt is set up
        RobotMotion motion = new RobotMotion(hardwareMap);
        Turret turret = new Turret(hardwareMap, "axon");
        turret.setForwardWhenLost(true);   // no tags: face forward
        ShotTable table = new ShotTable();
        double distance = Double.NaN;
        String distanceSource = "none";
        ElapsedTime sinceCameraDistance = new ElapsedTime();
        double learnAt = Double.NaN;       // distance of the last volley, for the short/long buttons
        String lastLearn = "";
        try {
            gate = hardwareMap.get(Servo.class, "gate");
            gate.setPosition(GATE_CLOSED_POS);                    // start closed
        } catch (Exception e) {
            gate = null;
        }
        plow = new Plow(hardwareMap, false);   // folds up at start, not in INIT
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);   // was REVERSE before the hub swap
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needs encoder cable plugged in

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

        while (opModeInInit()) {
            if (gamepad1.x) alliance = HiveTracker.Alliance.BLUE;
            if (gamepad1.b) alliance = HiveTracker.Alliance.RED;
            tracker.setAlliance(alliance);
            tracker.update();
            motion.update();

            telemetry.addLine("Drive test is ready. Point the turret straight forward, then press start.");
            telemetry.addData("Alliance", alliance + ". X blue, B red");
            telemetry.addData("Camera", !tracker.isConnected() ? "NOT CONNECTED"
                    : tracker.hasTarget() ? String.format(java.util.Locale.US, "sees our hive, %.0f in away", tracker.getTargetRangeIn())
                    : "no tags in view");
            telemetry.addData("Shot table", "%s%s", table.describe(), table.isLoadedFromFile() ? " (saved)" : " (defaults)");
            if (gate == null) telemetry.addLine("No \"gate\" servo in the config, so the gate is off.");
            if (!Turret.isServoSetUp()) telemetry.addLine("Turret not set up (run TurretServoTune), so it stays still.");
            telemetry.addLine();
            telemetry.addLine("Left stick drives, right stick turns.");
            telemetry.addLine("Left trigger once: shoot (stops by itself). Right bumper: intake on/off.");
            telemetry.addLine("Hold left bumper to spit balls out.");
            telemetry.addLine("Turret aims by itself. Hold dpad left/right to move it by hand.");
            telemetry.addLine("Dpad up: shot was short. Right trigger: shot was long.");
            telemetry.addLine("Y: open/close the gate. Dpad down: plow down/up.");
            telemetry.addLine("Hold A, B or X to run only the launcher, feeder or intake.");
            telemetry.update();
        }
        if (isStopRequested()) return;
        PoseStorage.alliance = alliance;
        plow.up();   // start with the plow folded up

        while (opModeIsActive()) {
            double x = Math.pow(gamepad1.left_stick_x, 3);   // strafe
            double y = -Math.pow(gamepad1.left_stick_y, 3);  // forward / back
            double rz = Math.pow(gamepad1.right_stick_x, 3); // turn

            leftBack.setPower((y - x) + rz);
            leftFront.setPower(y + x + rz);
            rightBack.setPower((y + x) - rz);
            rightFront.setPower((y - x) - rz);

            // Turret: tracks the hive by itself; holding dpad left/right moves it by hand
            double manual = 0;
            if (gamepad1.dpad_left || gamepad2.dpad_left) manual = -MANUAL_TURRET_POWER;
            else if (gamepad1.dpad_right || gamepad2.dpad_right) manual = MANUAL_TURRET_POWER;
            motion.update();
            tracker.update();
            turret.update(tracker, motion, manual);

            // Distance to the hive -> launcher speed (same as drive)
            double camRange = tracker.getTargetRangeIn();
            double odoRange = turret.getOdometryDistance(motion);
            if (!Double.isNaN(camRange)) {
                distance = Double.isNaN(distance) || !distanceSource.equals("camera")
                        ? camRange : 0.7 * distance + 0.3 * camRange;   // smooth out the jitter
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
            double shotDistance = Double.isNaN(distance) ? Double.NaN
                    : Math.max(12, distance - turret.getSpeedTowardTarget(motion) * BALL_FLIGHT_SEC);
            targetRpm = Double.isNaN(shotDistance) ? NO_DISTANCE_RPM : table.rpmFor(shotDistance);

            // Short / long: fix the speed for the distance of the last volley and save it
            double fixAt = Double.isNaN(learnAt) ? shotDistance : learnAt;
            boolean dpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
            boolean rightTrigger = gamepad1.right_trigger > 0.5;
            if (dpadUp && !lastDpadUp && !Double.isNaN(fixAt)) {
                table.shotWasShort(fixAt);
                table.save();
                lastLearn = String.format(java.util.Locale.US, "short from %.0f in, added %.0f RPM", fixAt, ShotTable.STEP_RPM);
                gamepad1.rumble(150);
            }
            if (rightTrigger && !lastRightTrigger && !Double.isNaN(fixAt)) {
                table.shotWasLong(fixAt);
                table.save();
                lastLearn = String.format(java.util.Locale.US, "long from %.0f in, took off %.0f RPM", fixAt, ShotTable.STEP_RPM);
                gamepad1.rumble(150);
            }
            lastDpadUp = dpadUp;
            lastRightTrigger = rightTrigger;

            // Intake: press right bumper to toggle
            if (gamepad1.right_bumper && !lastRightBumper) {
                intaking = !intaking;
                gamepad1.rumble(200);
            }
            lastRightBumper = gamepad1.right_bumper;

            // Launch: press left trigger ONCE. It spins up, opens the gate 2 s after reaching speed,
            // shoots until no ball has gone out for 1.5 s, then closes the gate and stops by itself.
            // Pressing it again in the middle stops right away.
            boolean leftTrigger = gamepad1.left_trigger > 0.5;
            if (leftTrigger && !lastLeftTrigger) {
                gamepad1.rumble(200);
                launching = !launching;
                gateOpen = false;
                gateOpenedThisLaunch = false;
                atSpeedLoops = 0;
            }
            lastLeftTrigger = leftTrigger;

            double launcherRpm = Math.abs(launcherMotor.getVelocity()) * 60.0 / LAUNCHER_TICKS_PER_REV;
            boolean launcherAtSpeed = Math.abs(launcherRpm - targetRpm) < LAUNCHER_TOLERANCE_RPM;

            // Gate, manual: tap Y to flip it open/closed (any time)
            if (gamepad1.y && !lastY) gateOpen = !gateOpen;
            lastY = gamepad1.y;

            // Plow: tap dpad down to fold it down or up
            boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;
            if (dpadDown && !lastDpadDown) plow.toggle();
            lastDpadDown = dpadDown;

            // Open once the launcher has been at speed for GATE_EXTRA_WAIT_SEC.
            atSpeedLoops = (launching && launcherAtSpeed) ? atSpeedLoops + 1 : 0;
            if (atSpeedLoops == 1) atSpeedTimer.reset();             // just got to speed
            if (launching && !gateOpenedThisLaunch && atSpeedLoops >= GATE_AT_SPEED_LOOPS
                    && atSpeedTimer.seconds() >= GATE_EXTRA_WAIT_SEC) {
                gateOpen = true;
                gateOpenedThisLaunch = true;
                openTimer.reset();
                lastBallTimer.reset();
                ballsOut = 0;
                wasDip = false;
                learnAt = shotDistance;          // dpad up / right trigger fix the speed for this distance
                lastLearn = "";
                gamepad1.rumble(100);
            }
            // While open: each ball makes the launcher dip. Close once none has gone out for a while.
            if (launching && gateOpenedThisLaunch) {
                boolean dip = launcherRpm < targetRpm - BALL_DIP_RPM;
                if (dip && !wasDip) { ballsOut++; lastBallTimer.reset(); }
                wasDip = dip;
                boolean noMoreBalls = openTimer.seconds() >= GATE_MIN_OPEN_SEC
                        && lastBallTimer.seconds() >= GATE_CLOSE_DELAY_SEC;
                if (noMoreBalls || openTimer.seconds() >= GATE_MAX_OPEN_SEC) {
                    launching = false;           // done: gate closed, everything stops
                    gateOpen = false;
                    gateOpenedThisLaunch = false;
                    atSpeedLoops = 0;
                    gamepad1.rumble(300);
                }
            }
            if (gate != null) gate.setPosition(gateOpen ? GATE_OPEN_POS : GATE_CLOSED_POS);

            // Work out what each motor should do, then set each one only once per loop
            // (setting a motor twice in one loop makes it stutter)
            boolean launcherOn = false;
            double intakePower = 0;
            boolean intakeMax = false;  // true = full power (shooting), not the INTAKE_RPM speed
            double feederPower = 0;
            boolean feederSlow = false; // true = run feeder at FEEDER_INTAKE_RPM

            if (launching) {
                launcherOn = true;
                intakePower = SPINUP_INTAKE_POWER;
                if (gateOpen || gate == null) {
                    feederPower = SPINUP_FEEDER_POWER;  // gate open: push the balls up to the launcher
                    intakeMax = true;                   // ...with the intake at full power too
                } else {
                    feederSlow = true;                  // gate closed: just stage the balls against it
                }
            } else if (intaking) {
                intakePower = INTAKE_SPEED;     // intake only, feeder stays off
            }

            // Test buttons (hold): run one motor on its own, overrides the above
            if (gamepad1.a) {
                launcherOn = true; // A = launcher only
            }
            if (gamepad1.b) {
                feederPower = SPINUP_FEEDER_POWER; // B = feeder only
                feederSlow = false;
            }
            if (gamepad1.x) {
                intakePower = INTAKE_SPEED;        // X = intake only
            }

            // Eject (hold left bumper): run intake + feeder backwards to spit out pollen.
            // Overrides everything else for those two motors.
            boolean ejecting = gamepad1.left_bumper;
            if (ejecting) {
                intakePower = -EJECT_POWER;
                feederSlow = false;
            }

            boolean boosting = launcherOn && launcherRpm < targetRpm - BOOST_BELOW_RPM;
            if (!launcherOn) {
                launcherMotor.setVelocity(0);
            } else if (boosting) {
                launcherMotor.setPower(1.0); // full power to recover speed fast after a ball
            } else {
                launcherMotor.setVelocity(targetRpm * LAUNCHER_TICKS_PER_REV / 60.0); // PIDF hold
            }
            if (intakeMax && !ejecting && intakePower > 0) intakeMotor.setPower(1.0);   // shooting: max speed
            else intakeMotor.setVelocity(intakePower * INTAKE_TICKS_PER_SEC); // intakePower 1.0 = INTAKE_RPM
            if (ejecting) {
                feederMotor.setVelocity(-EJECT_POWER * INTAKE_TICKS_PER_SEC); // same speed as intake, reversed
            } else if (feederSlow) {
                feederMotor.setVelocity(FEEDER_INTAKE_TICKS_PER_SEC); // slow staging speed
            } else {
                feederMotor.setPower(feederPower);
            }

            String doing;
            if (ejecting) doing = "spitting balls out";
            else if (launching) doing = gateOpen ? "shooting, " + ballsOut + " out so far" : "spinning up the launcher";
            else if (intaking) doing = "intaking";
            else doing = "driving";
            String testing = (gamepad1.a ? "launcher " : "") + (gamepad1.b ? "feeder " : "") + (gamepad1.x ? "intake" : "");
            if (!testing.isEmpty()) doing += ", testing only the " + testing.trim().replace(" ", " and ");
            telemetry.addData("Status", doing);
            telemetry.addLine();

            telemetry.addData("Launcher", "%.0f of %.0f RPM%s", launcherRpm, targetRpm,
                    !launcherOn ? ", off" : boosting ? ", full power to catch up" : launcherAtSpeed ? ", at speed" : "");
            telemetry.addData("Intake", "%.0f of %.0f RPM", Math.abs(intakeMotor.getVelocity()) * 60.0 / INTAKE_TICKS_PER_REV, INTAKE_RPM);
            telemetry.addData("Feeder", "%.0f RPM", feederMotor.getVelocity() * 60.0 / FEEDER_TICKS_PER_REV);
            telemetry.addLine();

            telemetry.addData("Plow", "%s (dpad down)", plow.describe());
            if (gate == null) {
                telemetry.addData("Gate", "not in the config");
            } else {
                String wait = "";
                if (launching && !gateOpen) {
                    wait = atSpeedLoops >= GATE_AT_SPEED_LOOPS
                            ? String.format(java.util.Locale.US, ", opens in %.1f s", Math.max(0, GATE_EXTRA_WAIT_SEC - atSpeedTimer.seconds()))
                            : ", opens 2 s after the launcher is at speed";
                }
                telemetry.addData("Gate", "%s (%.2f)%s", gateOpen ? "open, balls go up" : "closed",
                        gateOpen ? GATE_OPEN_POS : GATE_CLOSED_POS, wait);
            }
            telemetry.addLine();

            double ang = turret.getAngleDeg();
            telemetry.addData("Turret", Turret.isServoSetUp()
                    ? String.format(java.util.Locale.US, "%s, %.0f deg %s", turretWord(turret.getState()),
                            Math.abs(ang), ang >= 0 ? "left" : "right")
                    : "not set up, run TurretServoTune");
            if (turret.safetyStop() != null) telemetry.addLine("TURRET STOPPED: " + turret.safetyStop());
            if (turret.atRangeLimit()) telemetry.addLine("The hive is past the turret's range. Turn the robot.");
            telemetry.addData("Camera", !tracker.isConnected() ? "not connected"
                    : tracker.hasTarget() ? tracker.getTargetTagCount() + " tags on our hive" : "no tags in view");
            if (tracker.isConnected()) telemetry.addData("Tags seen", tracker.cellsSummary());
            telemetry.addData("Distance", Double.isNaN(distance) ? "unknown, launcher at " + (int) NO_DISTANCE_RPM
                    : String.format(java.util.Locale.US, "%.0f in (%s), wants %.0f RPM", distance, distanceSource, targetRpm));
            telemetry.addData("Last volley from", Double.isNaN(learnAt) ? "no volley yet"
                    : String.format(java.util.Locale.US, "%.0f in. Dpad up = short, right trigger = long", learnAt));
            if (!lastLearn.isEmpty()) telemetry.addData("Fixed", lastLearn);
            telemetry.addData("Shot table", table.describe());
            telemetry.update();
        }
        turret.stop();
    }

    private static String turretWord(Turret.State s) {
        switch (s) {
            case LOCKED: return "locked on";
            case COAST: return "lost the tags, coasting";
            case ODOMETRY: return "aiming from odometry";
            case HOLD: return "holding";
            case SEARCH: return "searching";
            case MANUAL: return "moved by hand";
            default: return "facing forward";
        }
    }
}
