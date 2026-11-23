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
 *   1. shoots the 4 preloads standing still at the start spot (4 of 8)
 *   2. gets 4 more (fastest flower, or the garden first if chosen)
 *   3. drives to the best spot for the SAME cell (never at the flower) and shoots -> 8 = TIP (+20)
 *   4. more pickups on the other side while there's time, each shot from the best spot
 *      for the new up cell (each 2 pickups = another tip)
 *   5. parks in the loading zone (+5)
 * Retries only happen if a grab actually comes back empty.
 */
@Autonomous(name = "ScrimmageAuto", group = "auto", preselectTeleOp = "TurretTrackTest")
public class ScrimmageAuto extends SmartAuto {
    @Override protected boolean pretend() { return true; }
    @Override protected boolean shortMenu() { return true; }
    @Override protected String title() { return "SCRIMMAGE AUTO (pretend)"; }
}
