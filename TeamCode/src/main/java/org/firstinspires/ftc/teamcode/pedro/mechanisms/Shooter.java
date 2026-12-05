package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Intake, feeder and launcher, with the same hardware and settings as drivetest.
 *   "intake"   goBILDA 1150 RPM, forward (was reversed before the hub swap), 500 RPM
 *   "feeder"   goBILDA 1150 RPM, reversed, 225 RPM while intaking, full power while shooting
 *   "launcher" goBILDA 6000 RPM, reversed, PIDF velocity + full-power boost after each ball
 *   "gate"     servo stick under the launcher: closed except while shooting (optional)
 * All three need their encoder cables plugged in.
 *
 * The launcher RPM is set from outside every loop, from the shot table.
 */
public class Shooter {

    // Intake
    public static double INTAKE_TICKS_PER_REV = 145.1;
    public static double INTAKE_RPM = 500;
    public static double INTAKE_SHOOT_POWER = 1.0;   // while shooting: full power
    // Feeder
    public static double FEEDER_TICKS_PER_REV = 145.1;
    public static double FEEDER_STAGE_RPM = 225;     // while intaking: stage balls under the gate
    public static double FEEDER_SHOOT_POWER = 0.75;  // while shooting (was 1.0)
    // Hold-speed feeding (drive turns it on): while shooting, the feeder and intake run on speed
    // control instead of plain power, so they keep their speed when the launcher pulls the battery
    // down or a ball drags on them. Each is set below its top speed so there's power left to push.
    public static double FEEDER_SHOOT_RPM = 860;     // 75% of the 1150 RPM motor
    public static double INTAKE_SHOOT_RPM = 1000;    // about 87% of the 1150 RPM motor
    // Launcher
    public static double LAUNCHER_TICKS_PER_REV = 28;
    // Old: LAUNCHER_P = 14.0 (was 65 before that), LAUNCHER_I = 0.0, LAUNCHER_D = 0.0, LAUNCHER_F = 11.7
    public static double LAUNCHER_P = 7.0,    // 12/4/26
             LAUNCHER_I = 0.0, LAUNCHER_D = 1.0, LAUNCHER_F = 11.7;
    public static double BOOST_BELOW_RPM = 80;       // full power when this far below target...
    public static double BOOST_UNTIL_RPM = 25;       // ...until this close (P 14 alone barely pushes the last 100 RPM)
    // Between balls: after a ball goes out the launcher slows down. This rule stopped the feeder
    // and intake dead until it was back up to speed. Off everywhere now: stopping left the next
    // ball sitting half under the gate, which is where the balls were jamming. drive had it off already.
    public static boolean WAIT_FOR_SPEED_BETWEEN_BALLS = false;
    /** Feeder and intake hold FEEDER_SHOOT_RPM / INTAKE_SHOOT_RPM while shooting (drive's setting, now the autos' too). */
    public static boolean HOLD_FEED_SPEED = true;
    // Jam: while shooting, the feeder nearly stopped means a ball is stuck. Back the feeder and
    // intake off for a moment so the ball drops loose, then push again.
    public static boolean UNJAM = true;
    public static double JAM_RPM = 200;              // feeder slower than this while shooting = stuck
    public static double JAM_SEC = 0.25;             // ...for this long
    public static double JAM_IGNORE_SEC = 0.3;       // not right after the gate opens (feeder still speeding up)
    public static double UNJAM_RPM = 400;            // backwards at this speed
    public static double UNJAM_SEC = 0.2;            // for this long
    public static int UNJAM_TRIES = 3;               // most back-offs in one volley
    // Gate closing: run the feeder backwards slowly for a moment with the gate still open, so a
    // leftover ball drops back down and the gate doesn't close on it. 0 = close right away.
    public static double PULL_BACK_SEC = 0.15;
    public static double PULL_BACK_RPM = 300;
    public static double PAUSE_BELOW_RPM = 100;      // a ball just went out: pause the feeder and intake
    public static double RESUME_WITHIN_RPM = 50;     // back within this of the target: feed the next ball
    public static double MAX_PAUSE_SEC = 0.6;        // never pause longer than this (low battery)
    public static double AT_SPEED_TOLERANCE_RPM = 150;
    // Gate (same numbers and timing as drivetest)
    // The only two places the gate ever goes. Same as drivetest (tuned 11/29/26). Open was 0.1
    // here, past drivetest's 0.13, which pushed the gate farther than it was tuned for.
    public static double GATE_CLOSED_POS = 0.2, GATE_OPEN_POS = 0.13;   // open was 0.1 (0.09 before that)
    /** The gate first opens only once the launcher has been at speed this long since it was turned on. */
    public static double GATE_OPEN_WAIT_SEC = 2.0;
    /** After feeding stops, the gate (and feeder and launcher) stay on this much longer for the last ball. */
    public static double GATE_CLOSE_DELAY_SEC = 0.5;   // was 1.0

    private final DcMotorEx intake, feeder, launcher;
    private final Servo gate;   // null if it's not in the config

    private boolean intaking = false, ejecting = false, spinning = false, feeding = false;
    private double targetRpm = 2250;   // until the OpMode sets one (was 2450)
    private boolean boosting = false;
    private boolean recovering = false;
    private boolean stageFeeder = true;
    private double stageFeederRpm = FEEDER_STAGE_RPM;
    private boolean staging = false;
    private final ElapsedTime pauseTimer = new ElapsedTime();
    private boolean warmedUp = false, wasAtSpeed = false;
    private boolean gateOpen = false, closing = false;   // closing: volley over, gate open 1 more second
    private boolean directGate = false;   // the OpMode does the gate timing itself (drive)
    private boolean pauseBetweenBalls = WAIT_FOR_SPEED_BETWEEN_BALLS;
    private boolean holdFeedSpeed = HOLD_FEED_SPEED;
    private double feederShootRpm = FEEDER_SHOOT_RPM;
    private boolean wasGateOpen = false, pullingBack = false, unjamming = false, slow = false;
    private int unjamsThisVolley = 0, unjamsTotal = 0;
    private final ElapsedTime openedTimer = new ElapsedTime();
    private final ElapsedTime slowTimer = new ElapsedTime();
    private final ElapsedTime unjamTimer = new ElapsedTime();
    private final ElapsedTime pullBackTimer = new ElapsedTime();
    private double gateOpenWaitSec = GATE_OPEN_WAIT_SEC;
    private boolean gateHeld = false;     // gate button: servo open, motors unchanged
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private final ElapsedTime closeTimer = new ElapsedTime();
    /** When false (pretend mode), every motor stays at 0 power. */
    private boolean outputsEnabled = true;

    public Shooter(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);   // was REVERSE before the hub swap
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        feeder.setDirection(DcMotorSimple.Direction.REVERSE);
        feeder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        feeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));

        Servo g;
        try { g = hardwareMap.get(Servo.class, "gate"); } catch (Exception e) { g = null; }
        gate = g;
        // Closed right away, in INIT. Before, nothing told the gate where to be until start, so it
        // hung loose with the preloads leaning on it.
        if (gate != null) gate.setPosition(GATE_CLOSED_POS);
    }

    /**
     * Launcher PIDF for this OpMode only (CycleAuto has its own). The LAUNCHER_P/I/D/F above stay
     * the same, so the next OpMode (drive) still gets those.
     */
    public void setLauncherPidf(double p, double i, double d, double f) {
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, i, d, f));
    }

    public boolean hasGate() { return gate != null; }
    /** The gate servo is open: while feeding, or held open with the gate button. */
    public boolean isGateOpen() { return isFeeding() || gateHeld || pullingBack; }
    /** Times the feeder backed off a stuck ball since the OpMode started. */
    public int getUnjamCount() { return unjamsTotal; }
    /** Backing off a stuck ball right now. */
    public boolean isUnjamming() { return unjamming; }
    public double getFeederRpm() { return feeder.getVelocity() * 60.0 / FEEDER_TICKS_PER_REV; }

    /**
     * True: the OpMode times the gate itself (drive does drivetest's timing). Feeding then opens
     * the gate right away and closing it is immediate, with no warm-up wait or extra second.
     */
    public void setDirectGate(boolean on) { directGate = on; }
    /**
     * False: keep the feeder and intake running while shooting even when the launcher dips.
     * True (autos): stop them until the launcher is back up to speed (WAIT_FOR_SPEED_BETWEEN_BALLS).
     */
    public void setPauseBetweenBalls(boolean on) { pauseBetweenBalls = on; }
    /** True: feeder and intake hold FEEDER_SHOOT_RPM / INTAKE_SHOOT_RPM while shooting instead of a fixed power. */
    public void setHoldFeedSpeed(boolean on) { holdFeedSpeed = on; }
    /** Feeder speed while shooting, for this OpMode only (FEEDER_SHOOT_RPM unless changed). */
    public void setFeederShootRpm(double rpm) { feederShootRpm = rpm; }
    /** How long the launcher must be at speed, after it's turned on, before the gate first opens (GATE_OPEN_WAIT_SEC by default). */
    public void setGateOpenWaitSec(double sec) { gateOpenWaitSec = sec; }
    /** Gate button, for clearing a jam: opens the servo without running the feeder. */
    public void setGateHeldOpen(boolean on) { gateHeld = on; }
    public boolean isGateHeldOpen() { return gateHeld; }

    public void setIntaking(boolean on) { intaking = on; }
    /** While intaking, also run the feeder slowly to stage balls under the gate (on by default). */
    public void setStageFeeder(boolean on) { stageFeeder = on; }
    /** Feeder speed while intaking with setStageFeeder on (FEEDER_STAGE_RPM unless changed). */
    public void setStageFeederRpm(double rpm) { stageFeederRpm = rpm; }
    /** Feeder only, slowly, with the intake off: stages balls under the closed gate while spinning up. */
    public void setStaging(boolean on) { staging = on; }
    public void setEjecting(boolean on) { ejecting = on; }
    public void setSpinning(boolean on) { spinning = on; }
    /** True while the launcher runs, including the last second after a volley while the gate is still open. */
    public boolean isSpinning() { return spinning || closing; }
    /**
     * Push balls into the launcher (feeder + intake, gate open). Waits until the launcher has been
     * at speed for GATE_OPEN_WAIT_SEC after it was turned on, then keeps going GATE_CLOSE_DELAY_SEC
     * after this is turned off, so the gate opens once and closes once per volley.
     */
    public void setFeeding(boolean on) { feeding = on; }
    public boolean isFeeding() { return gateOpen; }
    /** The launcher has been at speed long enough for the gate to open. Use this to decide when to start a volley. */
    public boolean isReadyToFeed() { return warmedUp && isAtSpeed(); }
    /** Open the gate on the next feed even if the launcher never settled (it took too long). */
    public void skipWarmUp() { if (isSpinning()) warmedUp = true; }

    public void setTargetRpm(double rpm) { targetRpm = rpm; }
    public double getTargetRpm() { return targetRpm; }

    public double getLauncherRpm() {
        return Math.abs(launcher.getVelocity()) * 60.0 / LAUNCHER_TICKS_PER_REV;
    }

    public boolean isIntaking() { return intaking; }

    /** Intake motor current in amps. A short spike means a ball was grabbed. */
    public double getIntakeAmps() { return intake.getCurrent(CurrentUnit.AMPS); }

    /** Intake speed in RPM. It dips briefly when a ball is grabbed. */
    public double getIntakeRpm() { return Math.abs(intake.getVelocity()) * 60.0 / INTAKE_TICKS_PER_REV; }

    public boolean isAtSpeed() {
        return isSpinning() && Math.abs(getLauncherRpm() - targetRpm) < AT_SPEED_TOLERANCE_RPM;
    }

    /** Turns every motor output off, for pretend mode. */
    public void setOutputsEnabled(boolean enabled) { outputsEnabled = enabled; }
    public boolean outputsEnabled() { return outputsEnabled; }

    /** Call once per loop. Each motor gets one command per loop so it doesn't stutter. */
    public void update() {
        // Gate timing: warm up once per launcher start, then one open and one close per volley.
        boolean atSpeedNow = Math.abs(getLauncherRpm() - targetRpm) < AT_SPEED_TOLERANCE_RPM;
        if (!isSpinning()) { warmedUp = false; wasAtSpeed = false; }
        else if (!warmedUp) {
            if (atSpeedNow && !wasAtSpeed) atSpeedTimer.reset();
            wasAtSpeed = atSpeedNow;
            if (atSpeedNow && atSpeedTimer.seconds() >= gateOpenWaitSec) warmedUp = true;
        }
        if (directGate) {
            gateOpen = feeding && isSpinning();
            closing = false;
        } else if (feeding && isSpinning() && warmedUp) {
            gateOpen = true;
            closing = false;
        } else if (gateOpen && !closing) {
            closing = true;                 // volley over: stay open 1 more second, then close
            closeTimer.reset();
        }
        if (closing && closeTimer.seconds() >= GATE_CLOSE_DELAY_SEC) {
            closing = false;
            gateOpen = false;
        }
        // Gate just opened: new volley. Gate just shut: pull the balls back before it really closes.
        if (gateOpen && !wasGateOpen) {
            openedTimer.reset();
            unjamsThisVolley = 0;
            unjamming = slow = pullingBack = false;
        }
        if (!gateOpen && wasGateOpen && PULL_BACK_SEC > 0 && !ejecting) {
            pullingBack = true;
            pullBackTimer.reset();
        }
        wasGateOpen = gateOpen;
        if (pullingBack && (gateOpen || ejecting || pullBackTimer.seconds() >= PULL_BACK_SEC)) pullingBack = false;
        if (!gateOpen) unjamming = slow = false;
        if (gate != null) gate.setPosition(outputsEnabled && isGateOpen() ? GATE_OPEN_POS : GATE_CLOSED_POS);
        if (!outputsEnabled) {
            intake.setPower(0);
            feeder.setPower(0);
            launcher.setPower(0);
            return;
        }
        double intakeTps = INTAKE_RPM * INTAKE_TICKS_PER_REV / 60.0;

        // Launcher
        double rpm = getLauncherRpm();
        boolean launcherOn = isSpinning();
        if (!launcherOn || rpm >= targetRpm - BOOST_UNTIL_RPM) boosting = false;
        else if (rpm < targetRpm - BOOST_BELOW_RPM) boosting = true;
        if (!launcherOn) launcher.setVelocity(0);
        else if (boosting) launcher.setPower(1.0);
        else launcher.setVelocity(targetRpm * LAUNCHER_TICKS_PER_REV / 60.0);

        // Intake + feeder
        if (!isFeeding()) recovering = false;
        if (ejecting) {
            intake.setVelocity(-intakeTps);
            feeder.setVelocity(-intakeTps);
        } else if (isFeeding()) {
            if (!pauseBetweenBalls) recovering = false;
            else if (recovering) {
                if (rpm >= targetRpm - RESUME_WITHIN_RPM || pauseTimer.seconds() >= MAX_PAUSE_SEC) recovering = false;
            } else if (rpm < targetRpm - PAUSE_BELOW_RPM) {
                recovering = true;
                pauseTimer.reset();
            }
            // Jam check: feeder pushing but barely turning
            if (UNJAM && !recovering && !unjamming && unjamsThisVolley < UNJAM_TRIES
                    && openedTimer.seconds() >= JAM_IGNORE_SEC) {
                boolean nowSlow = getFeederRpm() < JAM_RPM;
                if (nowSlow && !slow) slowTimer.reset();
                slow = nowSlow;
                if (slow && slowTimer.seconds() >= JAM_SEC) {
                    unjamming = true;
                    slow = false;
                    unjamsThisVolley++;
                    unjamsTotal++;
                    unjamTimer.reset();
                }
            }
            if (unjamming && unjamTimer.seconds() >= UNJAM_SEC) {
                unjamming = false;
                openedTimer.reset();               // give it the same head start as a fresh open
            }

            if (unjamming) {
                double back = -UNJAM_RPM * FEEDER_TICKS_PER_REV / 60.0;
                feeder.setVelocity(back);          // let the stuck ball drop loose
                intake.setVelocity(back);
            } else if (recovering) {
                intake.setPower(0);                // let the launcher get back up to speed
                feeder.setPower(0);
            } else if (holdFeedSpeed) {
                intake.setVelocity(INTAKE_SHOOT_RPM * INTAKE_TICKS_PER_REV / 60.0);
                feeder.setVelocity(feederShootRpm * FEEDER_TICKS_PER_REV / 60.0);
            } else {
                intake.setPower(INTAKE_SHOOT_POWER);   // shooting: intake full, feeder FEEDER_SHOOT_POWER
                feeder.setPower(FEEDER_SHOOT_POWER);
            }
        } else if (pullingBack) {
            feeder.setVelocity(-PULL_BACK_RPM * FEEDER_TICKS_PER_REV / 60.0);   // gate still open, balls drop back
            intake.setVelocity(0);
        } else if (staging) {
            intake.setVelocity(0);
            feeder.setVelocity(FEEDER_STAGE_RPM * FEEDER_TICKS_PER_REV / 60.0);
        } else if (intaking) {
            intake.setVelocity(intakeTps);
            if (stageFeeder) feeder.setVelocity(stageFeederRpm * FEEDER_TICKS_PER_REV / 60.0);
            else feeder.setPower(0);
        } else {
            intake.setVelocity(0);
            feeder.setPower(0);
        }
    }

    public void stop() {
        intaking = ejecting = spinning = feeding = false;
        gateOpen = closing = warmedUp = wasAtSpeed = gateHeld = false;
        wasGateOpen = pullingBack = unjamming = slow = false;
        if (gate != null) gate.setPosition(GATE_CLOSED_POS);
        intake.setPower(0);
        feeder.setPower(0);
        launcher.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Launcher", "%s, %.0f of %.0f RPM%s",
                !isSpinning() ? "off" : isAtSpeed() ? (warmedUp ? "at speed" : "at speed, settling before the gate opens") : "spinning up",
                getLauncherRpm(), targetRpm, boosting ? ", boost" : "");
        telemetry.addData("Intake", ejecting ? "ejecting" : unjamming ? "ball stuck, backing off"
                : isFeeding() ? "feeding (shooting)" : pullingBack ? "pulling balls back, gate closing"
                : intaking ? "intaking" : "off");
        if (unjamsTotal > 0) telemetry.addData("Jams cleared", unjamsTotal);
    }
}
