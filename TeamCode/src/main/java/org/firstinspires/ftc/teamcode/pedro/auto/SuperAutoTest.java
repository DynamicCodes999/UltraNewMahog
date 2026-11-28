package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * The simplest Pedro test. Drive only, every mechanism is off.
 *
 *   1. Drive forward 24 in
 *   2. Turn left 90 degrees in place
 *   3. Drive forward 24 in (toward the robot's original left)
 *
 * Start anywhere with a clear 3 ft square in front of the robot and to its left. The starting
 * spot counts as (0, 0) facing 0 degrees. It should end 24 in forward and 24 in left of where it
 * started, facing left.
 *
 *     end (24,24) facing left
 *        ^
 *        |  leg 3
 *        |
 *   start (0,0) ---leg 1--->  (24,0)  turn left here
 *
 * Each step ends once the robot is there and stopped. The screen shows how far off it ended
 * up. Big misses mean Pedro needs more tuning.
 */
@Autonomous(name = "SuperAutoTest", group = "auto", preselectTeleOp = "drive")
public class SuperAutoTest extends LinearOpMode {

    public static double LEG_IN = 24;             // length of each forward leg
    // A step is done when the robot is this close, pointing this close, and nearly stopped.
    public static double POS_TOL_IN = 1.5;
    public static double HEADING_TOL_DEG = 3;
    public static double STOPPED_IN_PER_SEC = 2;
    public static double STOPPED_RAD_PER_SEC = 0.15;

    private enum Step { FORWARD_1, TURN_LEFT, FORWARD_2, DONE }

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Follower follower = Constants.create(hardwareMap);
        if (follower == null) {
            while (opModeInInit() || opModeIsActive()) {
                telemetry.addLine("Pedro isn't set up (Constants.create() returned null).");
                telemetry.addLine("Set it up in Constants.java first.");
                telemetry.update();
            }
            return;
        }

        final double left90 = Math.toRadians(90);
        Pose start = new Pose(0, 0, 0);
        Pose afterLeg1 = new Pose(LEG_IN, 0, 0);
        Pose afterTurn = new Pose(LEG_IN, 0, left90);
        Pose afterLeg2 = new Pose(LEG_IN, LEG_IN, left90);

        follower.setPose(start);
        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            Pose p = follower.pose();
            telemetry.addLine("Forward, turn left 90, forward. Drive only.");
            telemetry.addLine("Clear " + (int) LEG_IN + " in in front of the robot and to its left.");
            telemetry.addData("Robot", "x %.1f, y %.1f, %.0f deg (should stay near 0)",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.update();
        }
        if (isStopRequested()) return;

        follower.setPose(start);
        follower.follow(line(start, afterLeg1).constant(0));
        Step step = Step.FORWARD_1;
        Pose target = afterLeg1;
        ElapsedTime clock = new ElapsedTime(), stepClock = new ElapsedTime();
        String results = "";

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            Pose p = follower.pose();

            double posErr = p.distance(target);
            double headErrDeg = Math.toDegrees(angleDiff(target.heading(), p.heading()));
            boolean stopped = follower.velocity().linSpeed() < STOPPED_IN_PER_SEC
                    && Math.abs(follower.velocity().omega) < STOPPED_RAD_PER_SEC;
            boolean arrived = step != Step.DONE && posErr < POS_TOL_IN
                    && Math.abs(headErrDeg) < HEADING_TOL_DEG && stopped;

            if (arrived) {
                results += String.format("%s: off by %.1f in, %.1f deg, %.1f s\n",
                        step, posErr, headErrDeg, stepClock.seconds());
                stepClock.reset();
                switch (step) {
                    case FORWARD_1:
                        step = Step.TURN_LEFT;
                        target = afterTurn;
                        follower.hold(afterTurn);   // turn in place to face left
                        break;
                    case TURN_LEFT:
                        step = Step.FORWARD_2;
                        target = afterLeg2;
                        follower.follow(line(afterTurn, afterLeg2).constant(left90));
                        break;
                    case FORWARD_2:
                        step = Step.DONE;
                        follower.hold(afterLeg2);
                        break;
                    default:
                        break;
                }
            }

            telemetry.addData("Step", step == Step.DONE ? "finished in %.1f s" : step + " for %.1f s",
                    step == Step.DONE ? clock.seconds() : stepClock.seconds());
            if (step != Step.DONE && stepClock.seconds() > 5 && stopped)
                telemetry.addLine("Stopped short of the target. Pedro needs tuning, or something is in the way.");
            telemetry.addData("Off by", "%.1f in, %.1f deg", posErr, headErrDeg);
            telemetry.addLine();
            telemetry.addData("Target", "x %.1f, y %.1f, %.0f deg",
                    target.x(), target.y(), Math.toDegrees(target.heading()));
            telemetry.addData("Robot", "x %.1f, y %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Speed", "%.1f in/s, %.2f rad/s",
                    follower.velocity().linSpeed(), follower.velocity().omega);
            if (!results.isEmpty()) {
                telemetry.addLine();
                telemetry.addLine(results);
            }
            telemetry.update();
        }
        follower.stop();
    }

    /** Smallest signed angle a - b, in radians (-pi..pi). */
    private static double angleDiff(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }
}
