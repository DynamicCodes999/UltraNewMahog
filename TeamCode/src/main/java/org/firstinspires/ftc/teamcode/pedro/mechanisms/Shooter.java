package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Intake + feeder + launcher, same hardware and settings as drivetest.
 *   "intake"   goBILDA 1150 RPM, reversed, 350 RPM
 *   "feeder"   goBILDA 1150 RPM, reversed, 150 RPM while intaking, full power while shooting
 *   "launcher" goBILDA 6000 RPM, reversed, PIDF velocity + full-power boost after each ball
 * All three need their encoder cables plugged in.
 *
 * The launcher RPM is set from outside every loop (from the shot table / distance).
 */
public class Shooter {

    // Intake
    public static double INTAKE_TICKS_PER_REV = 145.1;
    public static double INTAKE_RPM = 350;
    // Feeder
    public static double FEEDER_TICKS_PER_REV = 145.1;
    public static double FEEDER_STAGE_RPM = 150;     // while intaking: stage balls under the gate
    public static double FEEDER_SHOOT_POWER = 1.0;   // while shooting
    // Launcher
    public static double LAUNCHER_TICKS_PER_REV = 28;
    public static double LAUNCHER_P = 60.0, LAUNCHER_I = 0.0, LAUNCHER_D = 0.0, LAUNCHER_F = 11.7;
    public static double BOOST_BELOW_RPM = 100;      // full power when this far below target
    public static double AT_SPEED_TOLERANCE_RPM = 100;

    private final DcMotorEx intake, feeder, launcher;

    private boolean intaking = false, ejecting = false, spinning = false, feeding = false;
    private double targetRpm = 2450;
    private boolean boosting = false;
    /** False = PRETEND: every motor stays at 0 power no matter what is asked. */
    private boolean outputsEnabled = true;

    public Shooter(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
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
    }

    public void setIntaking(boolean on) { intaking = on; }
    public void setEjecting(boolean on) { ejecting = on; }
    public void setSpinning(boolean on) { spinning = on; }
    public boolean isSpinning() { return spinning; }
    /** Push balls into the launcher (feeder + intake). Only happens while spinning. */
    public void setFeeding(boolean on) { feeding = on; }
    public boolean isFeeding() { return feeding && spinning; }
    public void setTargetRpm(double rpm) { targetRpm = rpm; }
    public double getTargetRpm() { return targetRpm; }

    public double getLauncherRpm() {
        return Math.abs(launcher.getVelocity()) * 60.0 / LAUNCHER_TICKS_PER_REV;
    }

    public boolean isIntaking() { return intaking; }

    /** Intake motor current, amps (a short spike = a ball was grabbed). */
    public double getIntakeAmps() { return intake.getCurrent(CurrentUnit.AMPS); }

    /** Intake speed, RPM (dips briefly when a ball is grabbed). */
    public double getIntakeRpm() { return Math.abs(intake.getVelocity()) * 60.0 / INTAKE_TICKS_PER_REV; }

    public boolean isAtSpeed() {
        return spinning && Math.abs(getLauncherRpm() - targetRpm) < AT_SPEED_TOLERANCE_RPM;
    }

    /** Turn off every motor output (pretend mode for testing paths). */
    public void setOutputsEnabled(boolean enabled) { outputsEnabled = enabled; }
    public boolean outputsEnabled() { return outputsEnabled; }

    /** Call once per loop. Each motor gets exactly one command (no stutter). */
    public void update() {
        if (!outputsEnabled) {
            intake.setPower(0);
            feeder.setPower(0);
            launcher.setPower(0);
            return;
        }
        double intakeTps = INTAKE_RPM * INTAKE_TICKS_PER_REV / 60.0;

        // Launcher
        double rpm = getLauncherRpm();
        boosting = spinning && rpm < targetRpm - BOOST_BELOW_RPM;
        if (!spinning) launcher.setVelocity(0);
        else if (boosting) launcher.setPower(1.0);
        else launcher.setVelocity(targetRpm * LAUNCHER_TICKS_PER_REV / 60.0);

        // Intake + feeder
        if (ejecting) {
            intake.setVelocity(-intakeTps);
            feeder.setVelocity(-intakeTps);
        } else if (isFeeding()) {
            intake.setVelocity(intakeTps);
            feeder.setPower(FEEDER_SHOOT_POWER);
        } else if (intaking) {
            intake.setVelocity(intakeTps);
            feeder.setVelocity(FEEDER_STAGE_RPM * FEEDER_TICKS_PER_REV / 60.0);
        } else {
            intake.setVelocity(0);
            feeder.setPower(0);
        }
    }

    public void stop() {
        intaking = ejecting = spinning = feeding = false;
        intake.setPower(0);
        feeder.setPower(0);
        launcher.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Launcher", "%s  %.0f / %.0f RPM%s",
                !spinning ? "OFF" : isAtSpeed() ? "AT SPEED" : "SPINNING UP",
                getLauncherRpm(), targetRpm, boosting ? "  BOOST" : "");
        telemetry.addData("Intake/feed", ejecting ? "EJECTING" : isFeeding() ? "FEEDING (shooting)"
                : intaking ? "intaking" : "off");
    }
}
