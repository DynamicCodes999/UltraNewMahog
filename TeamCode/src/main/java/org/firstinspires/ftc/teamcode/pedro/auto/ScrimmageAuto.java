package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Scrimmage auto: SmartAuto with a short menu and pretend mode always on, so only the drive
 * moves. Shots, grabs and hive tips are pretend.
 *
 * What it does (8 pollen in the up cell tips the hive):
 *   1. shoots the 4 preloads from the start spot without moving (4 of 8)
 *   2. picks up 4 more from the fastest flower, or the garden first if picked
 *   3. drives to the best spot for the same cell and shoots, which makes 8 and tips it (+20)
 *   4. keeps picking up and shooting at the new up cell while there's time
 *      (every 2 pickups is another tip)
 *   5. parks in the loading zone (+5)
 * It only retries a grab that comes back empty.
 */
@Autonomous(name = "ScrimmageAuto", group = "auto", preselectTeleOp = "TurretTrackTest")
public class ScrimmageAuto extends SmartAuto {
    @Override protected boolean pretend() { return true; }
    @Override protected boolean shortMenu() { return true; }
    @Override protected String title() { return "ScrimmageAuto (pretend)"; }
}
