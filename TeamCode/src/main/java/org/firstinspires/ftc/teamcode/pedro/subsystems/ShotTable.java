package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Distance to the hive -> launcher RPM, for a FIXED-ANGLE shooter.
 *
 * With a fixed angle the only thing we can change is ball speed, so each distance needs its
 * own launcher RPM. This is a lookup table of (distance, RPM) points; distances in between
 * are interpolated in a straight line, and anything past the ends uses the end points.
 *
 * It LEARNS from your shots: after a shot, the operator presses
 *     "short" (ball fell short)  -> RPM at this distance goes UP by STEP_RPM
 *     "long"  (ball went over)   -> RPM at this distance goes DOWN by STEP_RPM
 * The change goes into the closest point (or a new point if none is close), so the table
 * fills in as you practice from different spots. Save it and it loads every run after.
 *
 * Saved on the Control Hub at /sdcard/FIRST/data/shot_table.csv (one "distance,rpm" per line).
 * Once it's good, copy the numbers from telemetry into DEFAULT_POINTS so they're in the code.
 */
public class ShotTable {

    /** Starting guesses: {distance in inches, launcher RPM}. Tune these by shooting. */
    public static double[][] DEFAULT_POINTS = {
            {36, 2200},
            {60, 2450},
            {84, 2750},
            {108, 3050},
            {132, 3350},
    };

    public static double STEP_RPM = 50;
    /** A correction within this distance of an existing point changes that point. */
    public static double MERGE_DISTANCE_IN = 8;
    public static double MIN_RPM = 1000, MAX_RPM = 5800;

    private static final File FILE = new File(AppUtil.ROBOT_DATA_DIR, "shot_table.csv");

    private final List<double[]> points = new ArrayList<>();
    private boolean loadedFromFile = false;

    public ShotTable() {
        if (!load()) resetToDefaults();
    }

    public void resetToDefaults() {
        points.clear();
        for (double[] p : DEFAULT_POINTS) points.add(new double[]{p[0], p[1]});
        sort();
    }

    /** Launcher RPM for this distance (inches). */
    public double rpmFor(double distanceIn) {
        if (points.isEmpty()) return 2450;
        if (distanceIn <= points.get(0)[0]) return points.get(0)[1];
        double[] last = points.get(points.size() - 1);
        if (distanceIn >= last[0]) return last[1];
        for (int i = 1; i < points.size(); i++) {
            double[] a = points.get(i - 1), b = points.get(i);
            if (distanceIn <= b[0]) {
                double t = (distanceIn - a[0]) / (b[0] - a[0]);
                return a[1] + t * (b[1] - a[1]);
            }
        }
        return last[1];
    }

    /** Ball fell short at this distance: more speed. */
    public void shotWasShort(double distanceIn) { adjust(distanceIn, +STEP_RPM); }

    /** Ball went long at this distance: less speed. */
    public void shotWasLong(double distanceIn) { adjust(distanceIn, -STEP_RPM); }

    private void adjust(double distanceIn, double deltaRpm) {
        if (Double.isNaN(distanceIn)) return;
        double[] nearest = null;
        for (double[] p : points) {
            if (Math.abs(p[0] - distanceIn) <= MERGE_DISTANCE_IN
                    && (nearest == null || Math.abs(p[0] - distanceIn) < Math.abs(nearest[0] - distanceIn))) {
                nearest = p;
            }
        }
        if (nearest != null) {
            nearest[1] = clamp(nearest[1] + deltaRpm);
        } else {
            points.add(new double[]{Math.round(distanceIn), clamp(rpmFor(distanceIn) + deltaRpm)});
            sort();
        }
    }

    /** Save to the Control Hub so it loads next time. */
    public void save() {
        StringBuilder sb = new StringBuilder();
        for (double[] p : points) sb.append(String.format(Locale.US, "%.0f,%.0f%n", p[0], p[1]));
        //noinspection ResultOfMethodCallIgnored
        FILE.getParentFile().mkdirs();
        ReadWriteFile.writeFile(FILE, sb.toString());
    }

    /** Delete the saved file and go back to DEFAULT_POINTS. */
    public void forgetSaved() {
        //noinspection ResultOfMethodCallIgnored
        FILE.delete();
        loadedFromFile = false;
        resetToDefaults();
    }

    private boolean load() {
        try {
            if (!FILE.exists()) return false;
            List<double[]> read = new ArrayList<>();
            for (String line : ReadWriteFile.readFile(FILE).split("\n")) {
                String[] parts = line.trim().split(",");
                if (parts.length != 2) continue;
                read.add(new double[]{Double.parseDouble(parts[0]), Double.parseDouble(parts[1])});
            }
            if (read.size() < 2) return false;
            points.clear();
            points.addAll(read);
            sort();
            loadedFromFile = true;
            return true;
        } catch (Exception e) {
            return false;
        }
    }

    public boolean isLoadedFromFile() { return loadedFromFile; }

    /** Table as text, e.g. "36:2200 60:2450 ..." for telemetry (copy into DEFAULT_POINTS). */
    public String describe() {
        StringBuilder sb = new StringBuilder();
        for (double[] p : points) sb.append(String.format(Locale.US, "%.0f:%.0f  ", p[0], p[1]));
        return sb.toString().trim();
    }

    private void sort() { Collections.sort(points, (a, b) -> Double.compare(a[0], b[0])); }

    private static double clamp(double rpm) { return Math.max(MIN_RPM, Math.min(MAX_RPM, rpm)); }
}
