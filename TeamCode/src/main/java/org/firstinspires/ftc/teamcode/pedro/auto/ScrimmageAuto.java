package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Scrimmage auto: the same "thinking" auto as SmartAuto, with a short INIT menu
 * (alliance, start, delay, trips, speed) and PRETEND mode always on:
 * only the drive moves; shots, grabs and a hive tip are pretend.
 *
 * What it shows off (the default plan, like top teams):
 *   1. shoots the 4 preloads into the up cell -> the hive TIPS (+20)
 *   2. sweeps our GARDEN (4 pollen); the first grab "misses" so you see it retry
 *   3. shoots them into the new up cell
 *   4. grabs from the fastest flower, shoots again -> 8 pollen = the hive TIPS again (+20)
 *   5. checks the clock before every trip, parks in the loading zone
 */
@Autonomous(name = "ScrimmageAuto", group = "auto", preselectTeleOp = "TurretTrackTest")
public class ScrimmageAuto extends SmartAuto {
    @Override protected boolean pretend() { return true; }
    @Override protected boolean shortMenu() { return true; }
    @Override protected String title() { return "SCRIMMAGE AUTO (pretend)"; }
}
