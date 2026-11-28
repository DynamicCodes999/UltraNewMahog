package org.firstinspires.ftc.teamcode.pedro.subsystems;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.*;

import com.skeletonarmy.marrow.prompts.BooleanPrompt;
import com.skeletonarmy.marrow.prompts.MultiOptionPrompt;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.prompts.ValuePrompt;

import org.firstinspires.ftc.teamcode.pedro.subsystems.HiveTracker.Alliance;

import java.util.ArrayList;
import java.util.List;

/**
 * The INIT menu (Marrow Prompter). Dpad up and down to pick, A to confirm, B to go back from the
 * summary. Fill it in after talking to your alliance partner.
 */
public class AutoSettings {

    public enum StartSpot {
        AUDIENCE_WALL("Against the wall closest to the crowd"),
        FAR_WALL("Against the wall farthest from the crowd");
        public final String label; StartSpot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum PreloadShot {
        FROM_START("Right where it starts"), DRIVE_CLOSER("Drive to the shooting spot first");
        public final String label; PreloadShot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    /** Places the robot can pick up pollen (BIOBUZZ field). */
    public enum Flower {
        GARDEN("Garden (balls along the crowd wall)"),
        ALLIANCE_WALL("Flower on our driver-station wall"),
        SCORING_SIDE("Flower on the far wall");
        public final String label; Flower(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum Trips {
        MAX("As many as time allows", 99),     // first, so it's the menu's default
        ZERO("0: just shoot the preloads, then park", 0),
        ONE("1 pickup", 1),
        TWO("2 pickups", 2),
        THREE("3 pickups", 3),
        FOUR("4 pickups", 4);
        public final String label; public final int count;
        Trips(String l, int c) { label = l; count = c; }
        @Override public String toString() { return label; }
    }

    public enum IfFlowerEmpty {
        NEXT_FLOWER("Try the next pickup spot"),
        SEARCH_BALLS("Look for loose balls (needs a camera that sees the floor)"),
        GO_SHOOT("Shoot what we have"),
        PARK("Go park");
        public final String label; IfFlowerEmpty(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum IfShotBlocked {
        BACKUP_SPOT("Move to the backup shooting spot"),
        SHOOT_ANYWAY("Shoot anyway (aim from memory)"),
        SKIP("Don't shoot, keep the balls");
        public final String label; IfShotBlocked(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum IfHiveTips {
        GO_TO_UP_SIDE("Move, if the shooting-spot choice says so"),
        SHOOT_FROM_HERE("Stay put, just turn the turret");
        public final String label; IfHiveTips(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum PartnerSide {
        NONE("Doesn't matter, we can go anywhere"),
        AUDIENCE_HALF("The crowd half of our side"),
        FAR_HALF("The far half of our side");
        public final String label; PartnerSide(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum ParkSpot {
        NEAREST("Loading zone, closest end"),
        A("Loading zone, crowd end"),
        B("Loading zone, far end");
        public final String label; ParkSpot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum Speed {
        SAFE("Slow and safe (60%)", 0.6),
        FAST("Full speed", 1.0);
        public final String label; public final double maxPower;
        Speed(String l, double p) { label = l; maxPower = p; }
        @Override public String toString() { return label; }
    }

    /** Pretend mode only: whether the hive pretends to tip. */
    public enum PretendTip {
        REALISTIC("Yes, like the real hive (3 pollen, then every 8)", -1),
        NEVER("No, it never tips", 0);
        public final String label; public final int afterVolley;
        PretendTip(String l, int v) { label = l; afterVolley = v; }
        @Override public String toString() { return label; }
    }

    /** Where to shoot from. The turret aims at whichever cell is up, so one spot can do both. */
    public enum ShootSpot {
        SMART("Robot picks the best spot (fastest, clear view)"),
        SMART_MOVING("Robot picks, and shoots while still driving"),
        SAME_SPOT("Always where it shot the preloads"),
        NEAREST("The closest shooting spot"),
        UP_CELL("In front of whichever cell is up");
        public final String label; ShootSpot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    // ---- chosen values (defaults if the menu is skipped) ----
    public Alliance alliance = Alliance.RED;
    public StartSpot start = StartSpot.AUDIENCE_WALL;
    public int startDelaySec = 0;
    public PreloadShot preloadShot = PreloadShot.FROM_START;
    public List<Flower> flowers = new ArrayList<>(java.util.Arrays.asList(Flower.values()));
    public Trips trips = Trips.MAX;
    public IfFlowerEmpty ifFlowerEmpty = IfFlowerEmpty.NEXT_FLOWER;
    public IfShotBlocked ifShotBlocked = IfShotBlocked.BACKUP_SPOT;
    public IfHiveTips ifHiveTips = IfHiveTips.GO_TO_UP_SIDE;
    public PartnerSide partnerSide = PartnerSide.NONE;
    public ParkSpot park = ParkSpot.NEAREST;
    public int parkMarginSec = 2;
    public Speed speed = Speed.SAFE;
    public PretendTip pretendTip = PretendTip.REALISTIC;
    public ShootSpot shootSpot = ShootSpot.SMART;
    /** Go to the garden on the first trip (it's next to the audience-wall start). Off because our 3 in intake only reaches 1 or 2 garden balls. */
    public boolean gardenFirst = false;
    /** Allowed to drive under our hive when that's clearly faster. It never stops there. */
    public boolean underHive = true;

    /** Adds every question. Call prompter.run() every INIT loop until it's done. */
    public static void addPrompts(Prompter p) { addPrompts(p, false); }

    /** shortMenu leaves out the match-strategy questions (for the scrimmage). */
    public static void addPrompts(Prompter p, boolean shortMenu) {
        if (shortMenu) {
            p.prompt("alliance", new OptionPrompt<>("Alliance color?", Alliance.RED, Alliance.BLUE))
             .prompt("start", new OptionPrompt<>("Where is the robot?", StartSpot.class))
             .prompt("delay", new ValuePrompt<>("Wait before starting (seconds)?", Integer.class, 0, 10, 0, 1))
             .prompt("trips", new OptionPrompt<>("How many pickups? (get balls, come back, shoot)", Trips.class))
             .prompt("gardenFirst", new BooleanPrompt("Garden first? (our intake only reaches 1 or 2 of its balls)", false))
             .prompt("shootSpot", new OptionPrompt<>("Where to shoot from?", ShootSpot.class))
             .prompt("underHive", new BooleanPrompt("Drive under our hive when it's faster? (never stops there)", true))
             .prompt("pretendTip", new OptionPrompt<>("Pretend the hive tips?", PretendTip.class))
             .prompt("speed", new OptionPrompt<>("How fast?", Speed.class))
             .showSummary();
            return;
        }
        p.prompt("alliance", new OptionPrompt<>("Alliance color?", Alliance.RED, Alliance.BLUE))
         .prompt("start", new OptionPrompt<>("Where is the robot?", StartSpot.class))
         .prompt("delay", new ValuePrompt<>("Wait before starting (seconds)? Lets the partner go first.", Integer.class, 0, 10, 0, 1))
         .prompt("preload", new OptionPrompt<>("Shoot the 4 preloads from", PreloadShot.class))
         .prompt("trips", new OptionPrompt<>("How many pickups? (get balls, come back, shoot)", Trips.class))
         .prompt("flowers", new MultiOptionPrompt<>("Where can it get balls? (leave out your partner's)",
                 true, false, 3, Flower.GARDEN, Flower.ALLIANCE_WALL, Flower.SCORING_SIDE))
                .showIf(() -> ((Trips) p.getOrDefault("trips", Trips.ONE)).count > 0)
         .prompt("gardenFirst", new BooleanPrompt("Garden first? (our intake only reaches 1 or 2 of its balls)", false))
                .showIf(() -> ((Trips) p.getOrDefault("trips", Trips.ONE)).count > 0)
         .prompt("flowerEmpty", new OptionPrompt<>("If a pickup spot is empty?", IfFlowerEmpty.class))
                .showIf(() -> ((Trips) p.getOrDefault("trips", Trips.ONE)).count > 0)
         .prompt("shootSpot", new OptionPrompt<>("Where to shoot from?", ShootSpot.class))
         .prompt("underHive", new BooleanPrompt("Drive under our hive when it's faster? (never stops there)", true))
         .prompt("blocked", new OptionPrompt<>("If a robot blocks our shot?", IfShotBlocked.class))
         .prompt("tips", new OptionPrompt<>("When the hive tips?", IfHiveTips.class))
         .prompt("partner", new OptionPrompt<>("Where does our partner drive? (we stay out)", PartnerSide.class))
         .prompt("park", new OptionPrompt<>("Where to park at the end?", ParkSpot.class))
         .prompt("parkMargin", new ValuePrompt<>("Extra seconds to save for parking?", Integer.class, 0, 6, 2, 1))
         .prompt("speed", new OptionPrompt<>("How fast?", Speed.class))
         .showSummary();
    }

    /** Reads the answers. Call it once prompter.isCompleted(). */
    public static AutoSettings from(Prompter p) {
        AutoSettings s = new AutoSettings();
        s.alliance = p.getOrDefault("alliance", s.alliance);
        s.start = p.getOrDefault("start", s.start);
        s.startDelaySec = p.getOrDefault("delay", s.startDelaySec);
        s.preloadShot = p.getOrDefault("preload", s.preloadShot);
        s.trips = p.getOrDefault("trips", s.trips);
        List<Flower> f = p.getOrDefault("flowers", null);
        if (f != null) s.flowers = new ArrayList<>(f);
        s.ifFlowerEmpty = p.getOrDefault("flowerEmpty", s.ifFlowerEmpty);
        s.ifShotBlocked = p.getOrDefault("blocked", s.ifShotBlocked);
        s.ifHiveTips = p.getOrDefault("tips", s.ifHiveTips);
        s.partnerSide = p.getOrDefault("partner", s.partnerSide);
        s.park = p.getOrDefault("park", s.park);
        s.parkMarginSec = p.getOrDefault("parkMargin", s.parkMarginSec);
        s.speed = p.getOrDefault("speed", s.speed);
        s.pretendTip = p.getOrDefault("pretendTip", s.pretendTip);
        s.gardenFirst = p.getOrDefault("gardenFirst", s.gardenFirst);
        s.shootSpot = p.getOrDefault("shootSpot", s.shootSpot);
        s.underHive = p.getOrDefault("underHive", s.underHive);
        // The short menu doesn't ask where to get balls, so the garden is only used if picked.
        if (f == null && !s.gardenFirst) s.flowers.remove(Flower.GARDEN);
        if (s.trips.count == 0) s.flowers.clear();
        return s;
    }

    /** The plan in one line, like "RED, audience wall. Shoot preloads, 2 pickups, park at the nearest end." */
    public String plan() {
        StringBuilder sb = new StringBuilder();
        sb.append(alliance).append(", ").append(start == StartSpot.AUDIENCE_WALL ? "audience wall" : "far wall");
        if (startDelaySec > 0) sb.append(", wait ").append(startDelaySec).append(" s");
        sb.append(". Shoot preloads");
        if (trips.count > 0) {
            sb.append(", ").append(trips == Trips.MAX ? "as many pickups as time allows"
                    : trips.count + (trips.count == 1 ? " pickup" : " pickups"));
            if (flowers.size() < Flower.values().length) sb.append(" from ").append(flowers);
        }
        sb.append(", park at the ").append(park == ParkSpot.NEAREST ? "nearest end" : park == ParkSpot.A ? "crowd end" : "far end");
        return sb.append('.').toString();
    }
}
