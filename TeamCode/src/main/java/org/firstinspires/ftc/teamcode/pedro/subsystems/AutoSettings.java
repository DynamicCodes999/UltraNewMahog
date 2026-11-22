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
 * The INIT menu (Marrow Prompter). Dpad up/down = pick, A = confirm, B = go back on the summary.
 * Set it AFTER talking to the alliance partner.
 */
public class AutoSettings {

    public enum StartSpot {
        AUDIENCE_WALL("Audience-side wall (the wall nearest the spectators, next to our garden)"),
        FAR_WALL("Rear wall (the wall farthest from the spectators)");
        public final String label; StartSpot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum PreloadShot {
        FROM_START("Shoot right from the start spot"), DRIVE_CLOSER("Drive to the shooting spot first");
        public final String label; PreloadShot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    /** Places the robot can pick up pollen (BIOBUZZ field). */
    public enum Flower {
        GARDEN("Our garden (4 pollen along the audience wall)"),
        ALLIANCE_WALL("Alliance-wall flower"),
        SCORING_SIDE("Scoring-side flower");
        public final String label; Flower(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum Trips {
        ZERO("0 - shoot preloads, then park", 0),
        ONE("1 trip to a flower", 1),
        TWO("2 trips", 2),
        THREE("3 trips", 3),
        FOUR("4 trips", 4),
        MAX("As many as time allows", 99);
        public final String label; public final int count;
        Trips(String l, int c) { label = l; count = c; }
        @Override public String toString() { return label; }
    }

    public enum IfFlowerEmpty {
        NEXT_FLOWER("Go to the next flower"),
        SEARCH_BALLS("Look for loose balls with the camera (needs camera tilt)"),
        GO_SHOOT("Go shoot what we have"),
        PARK("Go park");
        public final String label; IfFlowerEmpty(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum IfShotBlocked {
        BACKUP_SPOT("Move to the backup shooting spot"),
        SHOOT_ANYWAY("Aim by odometry and shoot anyway"),
        SKIP("Skip shooting, keep the balls");
        public final String label; IfShotBlocked(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum IfHiveTips {
        GO_TO_UP_SIDE("Drive to the up cell's shooting spot"),
        SHOOT_FROM_HERE("Stay and shoot if the turret can see the up cell");
        public final String label; IfHiveTips(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum PartnerSide {
        NONE("Nowhere / we can go anywhere"),
        AUDIENCE_HALF("Audience half of our side"),
        FAR_HALF("Far half of our side");
        public final String label; PartnerSide(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum ParkSpot {
        NEAREST("Loading zone, whichever end is closer"),
        A("Loading zone, end nearer the audience"),
        B("Loading zone, end nearer the rear wall");
        public final String label; ParkSpot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    public enum Speed {
        SAFE("SAFE (60% speed, use until Pedro is tuned well)", 0.6),
        FAST("FAST (full speed)", 1.0);
        public final String label; public final double maxPower;
        Speed(String l, double p) { label = l; maxPower = p; }
        @Override public String toString() { return label; }
    }

    /** Pretend mode only: when the hive "tips" (an event, not a time). */
    public enum PretendTip {
        REALISTIC("Like the real hive: 3 pollen tips it, then 8 more", -1),
        AFTER_TRIP_1("Right after the trip-1 volley", 2),
        AFTER_PRELOADS("Right after the preload volley", 1),
        AFTER_TRIP_2("Right after the trip-2 volley", 3),
        NEVER("Never (only a real tip seen by the camera)", 0);
        public final String label; public final int afterVolley;
        PretendTip(String l, int v) { label = l; afterVolley = v; }
        @Override public String toString() { return label; }
    }

    /** Where to shoot from. The turret aims at whichever cell is up, so one spot can do both. */
    public enum ShootSpot {
        SAME_SPOT("Same spot every time (where the preloads were shot)"),
        NEAREST("Whichever shooting spot is closest"),
        UP_CELL("The spot in front of the up cell");
        public final String label; ShootSpot(String l) { label = l; }
        @Override public String toString() { return label; }
    }

    // ---- chosen values (defaults if the menu is skipped) ----
    public Alliance alliance = Alliance.RED;
    public StartSpot start = StartSpot.AUDIENCE_WALL;
    public int startDelaySec = 0;
    public PreloadShot preloadShot = PreloadShot.FROM_START;
    public List<Flower> flowers = new ArrayList<>(java.util.Arrays.asList(Flower.values()));
    public Trips trips = Trips.TWO;
    public IfFlowerEmpty ifFlowerEmpty = IfFlowerEmpty.NEXT_FLOWER;
    public IfShotBlocked ifShotBlocked = IfShotBlocked.BACKUP_SPOT;
    public IfHiveTips ifHiveTips = IfHiveTips.GO_TO_UP_SIDE;
    public PartnerSide partnerSide = PartnerSide.NONE;
    public ParkSpot park = ParkSpot.NEAREST;
    public int parkMarginSec = 2;
    public Speed speed = Speed.SAFE;
    public PretendTip pretendTip = PretendTip.REALISTIC;
    /** Go to the garden on the first trip (it's right by the audience-wall start), then fastest. */
    public ShootSpot shootSpot = ShootSpot.SAME_SPOT;
    public boolean gardenFirst = false;   // our 3 in intake can only reach ~1-2 garden balls

    /** Queue every question. Call prompter.run() every INIT loop until it's done. */
    public static void addPrompts(Prompter p) { addPrompts(p, false); }

    /** shortMenu = only the essentials (scrimmage): alliance, start, delay, trips, speed. */
    public static void addPrompts(Prompter p, boolean shortMenu) {
        if (shortMenu) {
            p.prompt("alliance", new OptionPrompt<>("ALLIANCE", Alliance.RED, Alliance.BLUE))
             .prompt("start", new OptionPrompt<>("START SPOT - where is the robot placed?", StartSpot.class))
             .prompt("delay", new ValuePrompt<>("START DELAY (s)", Integer.class, 0, 10, 0, 1))
             .prompt("trips", new OptionPrompt<>("TRIPS - pickup -> grab -> shoot = 1 trip", Trips.class))
             .prompt("gardenFirst", new BooleanPrompt("GARDEN FIRST? (our intake reaches only ~1-2 garden balls) (yes = garden on trip 1, then the fastest flower)", false))
             .prompt("shootSpot", new OptionPrompt<>("SHOOTING SPOT", ShootSpot.class))
             .prompt("pretendTip", new OptionPrompt<>("PRETEND HIVE TIP - when should it happen?", PretendTip.class))
             .prompt("speed", new OptionPrompt<>("SPEED", Speed.class))
             .showSummary();
            return;
        }
        p.prompt("alliance", new OptionPrompt<>("ALLIANCE", Alliance.RED, Alliance.BLUE))
         .prompt("start", new OptionPrompt<>("START SPOT - where is the robot placed?", StartSpot.class))
         .prompt("delay", new ValuePrompt<>("START DELAY (s) - wait so the partner can go first", Integer.class, 0, 10, 0, 1))
         .prompt("preload", new OptionPrompt<>("PRELOAD SHOT", PreloadShot.class))
         .prompt("trips", new OptionPrompt<>("TRIPS - flower -> grab -> shoot = 1 trip", Trips.class))
         .prompt("flowers", new MultiOptionPrompt<>("PICKUP SPOTS WE MAY USE (skip the partner's)",
                 true, false, 3, Flower.GARDEN, Flower.ALLIANCE_WALL, Flower.SCORING_SIDE))
                .showIf(() -> ((Trips) p.getOrDefault("trips", Trips.ONE)).count > 0)
         .prompt("gardenFirst", new BooleanPrompt("GARDEN FIRST? (our intake reaches only ~1-2 garden balls) (yes = garden on trip 1, then the fastest)", false))
                .showIf(() -> ((Trips) p.getOrDefault("trips", Trips.ONE)).count > 0)
         .prompt("flowerEmpty", new OptionPrompt<>("IF A FLOWER IS EMPTY", IfFlowerEmpty.class))
                .showIf(() -> ((Trips) p.getOrDefault("trips", Trips.ONE)).count > 0)
         .prompt("shootSpot", new OptionPrompt<>("SHOOTING SPOT", ShootSpot.class))
         .prompt("blocked", new OptionPrompt<>("IF A ROBOT BLOCKS OUR SHOT", IfShotBlocked.class))
         .prompt("tips", new OptionPrompt<>("IF THE HIVE TIPS", IfHiveTips.class))
         .prompt("partner", new OptionPrompt<>("PARTNER WORKS IN (we stay out)", PartnerSide.class))
         .prompt("park", new OptionPrompt<>("PARK (always last)", ParkSpot.class))
         .prompt("parkMargin", new ValuePrompt<>("EXTRA PARK TIME (s) - safety margin when leaving to park", Integer.class, 0, 6, 2, 1))
         .prompt("speed", new OptionPrompt<>("SPEED", Speed.class))
         .showSummary();
    }

    /** Read the answers (call once prompter.isCompleted()). */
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
        if (s.trips.count == 0) s.flowers.clear();
        return s;
    }

    /** One line in plain words, e.g. "RED, audience wall start: shoot preloads -> 2 trips -> park nearest". */
    public String plan() {
        StringBuilder sb = new StringBuilder();
        sb.append(alliance).append(", ").append(start).append(" start");
        if (startDelaySec > 0) sb.append(", wait ").append(startDelaySec).append("s");
        sb.append(": shoot preloads");
        if (trips.count > 0) {
            sb.append(" -> ").append(trips == Trips.MAX ? "max" : String.valueOf(trips.count))
              .append(" trip(s), flowers ").append(flowers).append(" (fastest first, follows the up cell)");
        }
        sb.append(" -> park ").append(park == ParkSpot.NEAREST ? "nearest" : park.name());
        return sb.toString();
    }
}
