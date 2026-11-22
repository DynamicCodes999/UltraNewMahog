package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing setup: goBILDA Pinpoint (2 odometry pods + its own IMU) and the mecanum drive.
 *
 * NOT TUNED YET. create() returns null until FORESIGHT is filled in, so nothing tries to
 * drive a path with wrong numbers. Everything that uses Pedro checks for null and falls back.
 *
 * Tuning order (Pedro AutoTune procedures in the procedures folder):
 *   1. Mecanum Tuner   -> check the motor directions below
 *   2. Pinpoint Tuner  -> paste pod type, directions and offsets into pinpoint()
 *   3. Foresight Tuner -> paste the generated ForesightConfig into foresight()
 */
public class Constants {

    /** Pinpoint name in the Driver Hub configuration. */
    public static String PINPOINT_NAME = "pinpoint";

    /** Same motor names/directions as the teleops (left side reversed). Confirm with the Mecanum Tuner. */
    public static MecanumConfig drivetrain() {
        return new MecanumConfig(c -> {
            c.frontLeftName.set("leftFront");
            c.backLeftName.set("leftBack");
            c.frontRightName.set("rightFront");
            c.backRightName.set("rightBack");
            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        });
    }

    /** PLACEHOLDER pod values: replace with the Pinpoint Tuner output. */
    public static PinpointConfig pinpoint() {
        return new PinpointConfig(c -> {
            c.name.set(PINPOINT_NAME);
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodOffset.set(0.0);   // TODO tune
            c.yPodOffset.set(0.0);   // TODO tune
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);  // TODO tune
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);  // TODO tune
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });
    }

    /**
     * Paste the Foresight Tuner's generated config here, e.g.
     *   return new ForesightConfig(c -> { ... });
     * While this returns null, create() returns null (Pedro "not tuned").
     */
    public static ForesightConfig foresight() {
        return null;
    }

    public static Follower create(HardwareMap h) {
        ForesightConfig foresight = foresight();
        if (foresight == null) return null;
        return new Follower(new PinpointLocalizer(h, pinpoint()), new Mecanum(h, drivetrain()), new Foresight(foresight));
    }
}
