package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Pedro Pathing AutoTune. These show up on the AutoTune web page:
 *   1. Connect the laptop to the robot's Wi-Fi
 *   2. Open http://192.168.43.1:10158 in a browser
 *   3. Run them in order: Mecanum Tuner -> Pinpoint Tuner -> Foresight Tuner -> Tests
 * Each tuner ends with generated Java code: paste it into Constants.
 */
public class Tuning {

    @Tuner(name = "1. Mecanum Tuner (motor directions)")
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner(name = "2. Pinpoint Tuner (odometry pods)")
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    @Tuner(name = "3. Foresight Tuner (path following)")
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.pinpoint()),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrain()));
    }

    @Tuner(name = "4. Tests (line, curve, hold, localization)")
    public static Procedure tests() {
        ForesightConfig foresight = Constants.foresight();
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrain()),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.pinpoint()),
                foresight == null ? null : () -> new Foresight(foresight));
    }
}
