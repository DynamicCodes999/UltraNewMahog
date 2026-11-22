package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Scrimmage auto: the same "thinking" auto as SmartAuto, with a short INIT menu
 * (alliance, start, delay, trips, speed) and PRETEND mode always on:
 * only the drive moves; shots, grabs and a hive tip are pretend.
 *
 * What it does (it takes 8 pollen in the up cell to tip the hive):
 *   1. shoots the 4 preloads (4 of 8)
 *   2. gets 4 more (fastest flower, or the garden first if chosen)
 *   3. shoots them from the same spot -> 8 = the hive TIPS (+20)
 *   4. more pickups while there's time (each 2 pickups = another tip)
 *   5. parks in the loading zone (+5)
 * Retries only happen if a grab actually comes back empty.
 */
@Autonomous(name = "ScrimmageAuto", group = "auto", preselectTeleOp = "TurretTrackTest")
public class ScrimmageAuto extends SmartAuto {
    @Override protected boolean pretend() { return true; }
    @Override protected boolean shortMenu() { return true; }
    @Override protected String title() { return "SCRIMMAGE AUTO (pretend)"; }
}
