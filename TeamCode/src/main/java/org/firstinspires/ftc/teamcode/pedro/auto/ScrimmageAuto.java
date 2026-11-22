package org.firstinspires.ftc.teamcode.pedro.auto;

import org.firstinspires.ftc.teamcode.pedro.subsystems.*;
import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Scrimmage auto: the same "thinking" auto as SmartAuto, with a short INIT menu
 * (alliance, start, delay, trips, speed) and PRETEND mode always on:
 * only the drive moves; shots, grabs and a hive tip are pretend.
 *
 * What it shows off: shoots preloads, drives to the fastest flower (rolling in without
 * stopping), grabs, shoots, reacts to the hive tip by switching to the other side's flower
 * and shooting spot, checks the clock before every trip, and parks at the nearest spot.
 */
@Autonomous(name = "ScrimmageAuto", group = "auto", preselectTeleOp = "TurretTrackTest")
public class ScrimmageAuto extends SmartAuto {
    @Override protected boolean pretend() { return true; }
    @Override protected boolean shortMenu() { return true; }
    @Override protected String title() { return "SCRIMMAGE AUTO (pretend)"; }
}
