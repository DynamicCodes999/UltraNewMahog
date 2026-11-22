package org.firstinspires.ftc.teamcode.pedro.mechanisms;

/**
 * Mecanum wheel mixing with a selectable strafe pattern.
 *
 * Forward/back and turning were right on the robot but strafing wasn't. Every wiring/wheel
 * mistake that leaves forward + turning correct falls into one of these 4 strafe patterns:
 *
 *   0 STANDARD      normal mecanum
 *   1 REVERSED      strafes the wrong way (left goes right)
 *   2 LEFT SWAPPED  left front/back motor ports swapped (strafe turns/curves the robot)
 *   3 RIGHT SWAPPED right front/back motor ports swapped (strafe turns/curves the robot)
 *
 * In drivetest press Y to cycle through them and pick the one that slides straight.
 * Then set STRAFE_MODE below to that number so it's permanent.
 */
public class MecanumMix {

    /** Pick 0-3 (see above). Changed live by the Y button in drivetest until the app restarts. */
    public static int STRAFE_MODE = 0;

    public static final String[] NAMES = {"0 STANDARD", "1 REVERSED", "2 LEFT SWAPPED", "3 RIGHT SWAPPED"};

    // Strafe sign for each wheel: leftFront, leftBack, rightFront, rightBack
    private static final double[][] SIGNS = {
            { 1, -1, -1,  1},  // 0 standard
            {-1,  1,  1, -1},  // 1 reversed
            {-1,  1, -1,  1},  // 2 left front/back swapped
            { 1, -1,  1, -1},  // 3 right front/back swapped
    };

    public static void nextMode() {
        STRAFE_MODE = (STRAFE_MODE + 1) % SIGNS.length;
    }

    public static String modeName() {
        return NAMES[STRAFE_MODE];
    }

    /**
     * @param y    forward (+)
     * @param x    strafe right (+)
     * @param turn turn right (+)
     * @return powers {leftFront, leftBack, rightFront, rightBack}
     */
    public static double[] powers(double y, double x, double turn) {
        double[] s = SIGNS[STRAFE_MODE];
        return new double[]{
                y + s[0] * x + turn,
                y + s[1] * x + turn,
                y + s[2] * x - turn,
                y + s[3] * x - turn,
        };
    }
}
