package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Scrimmage auto: SmartAuto with a short menu and pretend mode always on, so only the drive
 * moves. Shots, grabs and hive tips are pretend.
 *
 * What it does (the up cell starts with 3 nectar, so 3 pollen tip it the first time, then 8):
 *   1. shoots the 4 preloads from the start spot without moving. The 3rd tips the hive (+20),
 *      and the 4th lands in the new up cell (1 of 8)
 *   2. picks up 4 from the fastest flower, or the garden first if picked
 *   3. drives to the best spot for the new up cell and shoots (5 of 8)
 *   4. picks up 4 more and shoots, which tips it again (+20) with 1 to spare
 *   5. keeps going while there's time, then parks in the loading zone (+5)
 * It only retries a grab that comes back empty.
 */
@Autonomous(name = "ScrimmageAuto", group = "auto", preselectTeleOp = "TurretTrackTest")
public class ScrimmageAuto extends SmartAuto {
    @Override protected boolean pretend() { return true; }
    @Override protected boolean shortMenu() { return true; }
    @Override protected String title() { return "ScrimmageAuto (pretend)"; }
}
