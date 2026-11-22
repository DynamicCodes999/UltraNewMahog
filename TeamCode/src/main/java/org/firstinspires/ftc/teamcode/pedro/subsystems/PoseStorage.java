package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.pedropathing.math.Pose;

/** Hands the auto's final position to teleop (static = survives between OpModes until restart). */
public class PoseStorage {
    public static Pose lastPose = null;
    public static double turretAngleDeg = 0;
    public static boolean valid = false;
}
