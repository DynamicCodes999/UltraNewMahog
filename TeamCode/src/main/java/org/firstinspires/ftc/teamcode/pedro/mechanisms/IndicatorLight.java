package org.firstinspires.ftc.teamcode.pedro.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * goBILDA RGB Indicator Light. It plugs into a servo port and is set up in the config as a servo.
 * The servo position picks the color (goBILDA's chart). Colors in between blend, so nudge a
 * number if a color looks off.
 * If there's no light in the config, every call does nothing.
 */
public class IndicatorLight {

    public static double OFF = 0.0;
    public static double RED = 0.277;
    public static double ORANGE = 0.333;
    public static double YELLOW = 0.388;
    public static double SAGE = 0.444;
    public static double GREEN = 0.500;
    public static double TEAL = 0.530;   // between green and azure
    public static double AZURE = 0.555;
    public static double BLUE = 0.611;
    public static double INDIGO = 0.666;
    public static double VIOLET = 0.722;
    public static double WHITE = 1.0;

    private final Servo light;
    private double last = Double.NaN;

    public IndicatorLight(HardwareMap hardwareMap, String name) {
        Servo s;
        try { s = hardwareMap.get(Servo.class, name); } catch (Exception e) { s = null; }
        light = s;
    }

    public boolean isConnected() { return light != null; }

    /** One of the colors above. Only sends a new position when the color changes. */
    public void set(double color) {
        if (light == null || color == last) return;
        light.setPosition(color);
        last = color;
    }

    public void off() { set(OFF); }
}
