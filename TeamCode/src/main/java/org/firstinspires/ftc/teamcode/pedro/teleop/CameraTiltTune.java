package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.subsystems.BallFinder;

/**
 * Finds the two camera tilt servo positions: one looking up at the hive tags, one looking down
 * at the floor for pollen. No driving.
 *
 *   Dpad up / down     tilt the camera up / down a small step (hold to keep going)
 *   Bumpers            tiny steps, for the last bit
 *   X                  remember this position as "looking at the tags"
 *   B                  remember this position as "looking at the floor"
 *   Y                  switch the Limelight between the tag pipeline and the pollen pipeline
 *
 * Copy the two numbers into BallFinder (TILT_UP_POS and TILT_DOWN_POS), and measure the camera
 * angle at each with a phone level app on the flat back of the Limelight.
 */
@TeleOp(name = "CameraTiltTune", group = "test")
public class CameraTiltTune extends LinearOpMode {

    public static double STEP = 0.01, FINE_STEP = 0.002, REPEAT_SEC = 0.15;
    /** Which way "dpad up" moves the servo. Flip to -1 if dpad up tilts the camera down. */
    public static double UP_DIRECTION = 1;

    @Override
    public void runOpMode() {
        Servo tilt;
        try { tilt = hardwareMap.get(Servo.class, "cameraTilt"); } catch (Exception e) { tilt = null; }
        Limelight3A limelight;
        try { limelight = hardwareMap.get(Limelight3A.class, "limelight"); } catch (Exception e) { limelight = null; }

        double pos = Double.isNaN(BallFinder.TILT_UP_POS) ? 0.5 : BallFinder.TILT_UP_POS;
        double upPos = Double.NaN, downPos = Double.NaN;
        int pipeline = BallFinder.HIVE_PIPELINE;
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(pipeline);
            limelight.start();
        }

        telemetry.addLine("Camera tilt tuning is ready. No driving.");
        if (tilt == null) telemetry.addLine("NO \"cameraTilt\" SERVO IN THE CONFIG. Add it, then restart.");
        if (limelight == null) telemetry.addLine("No \"limelight\" in the config. The tilt still works.");
        telemetry.addLine();
        telemetry.addLine("Dpad up/down: tilt a step. Bumpers: tiny steps.");
        telemetry.addLine("X: save as looking at the tags. B: save as looking at the floor.");
        telemetry.addLine("Y: switch between the tag and pollen pipelines.");
        telemetry.addLine();
        telemetry.addData("Starts at", "%.3f. Watch the camera when you press start, and stop if it hits anything.", pos);
        telemetry.update();

        waitForStart();

        ElapsedTime repeat = new ElapsedTime();
        boolean lastUp = false, lastDown = false;
        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean newPress = (up && !lastUp) || (down && !lastDown);
            if (newPress || ((up || down) && repeat.seconds() > REPEAT_SEC)) {
                pos += (up ? STEP : -STEP) * UP_DIRECTION;
                repeat.reset();
            }
            lastUp = up;
            lastDown = down;
            if (gamepad1.rightBumperWasPressed()) pos += FINE_STEP * UP_DIRECTION;
            if (gamepad1.leftBumperWasPressed()) pos -= FINE_STEP * UP_DIRECTION;
            pos = Range.clip(pos, 0, 1);
            if (tilt != null) tilt.setPosition(pos);

            if (gamepad1.xWasPressed()) { upPos = pos; gamepad1.rumble(150); }
            if (gamepad1.bWasPressed()) { downPos = pos; gamepad1.rumble(150); }
            if (gamepad1.yWasPressed() && limelight != null) {
                pipeline = pipeline == BallFinder.HIVE_PIPELINE ? BallFinder.BALL_PIPELINE : BallFinder.HIVE_PIPELINE;
                limelight.pipelineSwitch(pipeline);
            }

            telemetry.addData("Servo position", "%.3f", pos);
            telemetry.addLine();
            telemetry.addData("Looking at the tags (X)", Double.isNaN(upPos) ? "not saved yet" : String.format("%.3f", upPos));
            telemetry.addData("Looking at the floor (B)", Double.isNaN(downPos) ? "not saved yet" : String.format("%.3f", downPos));
            telemetry.addLine("Copy these into BallFinder as TILT_UP_POS and TILT_DOWN_POS.");
            telemetry.addLine();
            if (limelight != null) {
                LLResult r = limelight.getLatestResult();
                boolean tags = pipeline == BallFinder.HIVE_PIPELINE;
                String seen;
                if (r == null || !r.isValid()) seen = "nothing";
                else if (tags) seen = r.getFiducialResults().size() + " tag(s)";
                else seen = r.getColorResults().size() + " pollen blob(s)";
                telemetry.addData("Pipeline", "%d, %s (Y switches)", pipeline, tags ? "tags" : "pollen");
                telemetry.addData("Camera sees", seen);
            }
            telemetry.update();
        }
    }
}
