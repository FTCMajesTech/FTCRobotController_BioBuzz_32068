package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/17, REWRITTEN 12/18: REV Color Sensor V3 above the intake, pointing down.
// Tells if a ball is there, what kind it is, and counts balls coming in.
//
// CHANGED 12/18 - SIZE AND COLOR MUST AGREE before a ball is counted:
//   - A ball only counts when (1) it has been at ball distance for a few readings, AND
//     (2) its color has read as a real ball color (yellow, red or blue) a few times, AND
//     (3) the size matches that color.
//   - Anything that fails is REJECTED: it isn't counted and doesn't go into the shooting order,
//     but it is shown in the test list with the reason, so you can see what's being filtered out.
//   - This protects against the latex tubing (or anything else) being mistaken for a ball.
//   All the earlier features stay: hole filtering, touching-ball splitting, arrival counting.
// =====================================================================================

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Call update() once every loop.
 *
 * SIZE: the sensor measures distance. A Pollen comes to about 3.0, a Nectar to about 1.5
 *       (the intake pivots up for Nectar), and the empty intake reads about 5.5.
 * COLOR: decided by the green/red ratio (CHANGED 12/18). Pollen ~1.7, red Nectar ~0.75.
 *
 * How size and color are combined:
 *   yellow + Pollen-sized ............. POLLEN (counted)
 *   red/blue + Nectar-sized ........... NECTAR (counted)
 *   red/blue + Pollen-sized ........... NECTAR (counted). A Nectar can look small before the
 *                                       intake finishes pivoting, but a Pollen is never red/blue.
 *   yellow + Nectar-sized ............. REJECTED. Too close to be a Pollen: something else.
 *   unclear color + Nectar-sized ...... NECTAR (counted). CHANGED 12/18: size is reliable for Nectar.
 *   unclear color + Pollen-sized ...... REJECTED.
 *   only there for a moment ........... REJECTED.
 *
 * Settings are from sensor readings on 12/18. Tune them with ColorSensorTest.
 */
public class BallSensor {

    public static String SENSOR_NAME = "colorsensor";

    // ---- Distance (sensor readings, not ruler cm) ----
    // Measured 12/18: empty intake 5.4-5.8, Pollen closest ~3.0, Nectar closest ~1.5
    // CHANGED 12/18: some Pollen (off to the side) only got to 3.9-4.1 and two never registered,
    // so these moved closer to the empty reading (5.4-5.8). The color check now stops the empty
    // intake from ever counting, so this is safe.
    public static double BALL_PRESENT_CM = 5.0;        // closer than this = something is there
    public static double BALL_GONE_CM = 5.25;          // farther than this = it's gone (below the empty reading)
    public static double NECTAR_CLOSER_THAN_CM = 2.2;  // closest point nearer than this = Nectar-sized
    public static double CLASSIFY_CM = 5.0;            // CHANGED 12/18: read color whenever something is there

    // ---- NEW 12/18: what it takes to count as a real ball ----
    public static int MIN_BALL_READINGS = 3;           // must be there at least this many loops
    public static int MIN_COLOR_READINGS = 2;          // its ball color must be read at least this many times
    public static boolean REQUIRE_BALL_COLOR = true;   // false = count anything ball-sized, even with no clear color

    // ---- Wiffle-ball holes and touching balls ----
    public static int FILTER_SIZE = 3;                 // middle value of the last 3 distance readings (a hole can't win)
    // CHANGED 12/18 from the robot traces: the sensor only gives a NEW distance about every 100 ms
    // (the same number repeats for ~7 loops). So "gone" is now measured in time, not loops, and the
    // dip between two back-to-back Pollen was only ~0.6 (4.0 -> 4.6 -> 4.0), lasting ~8 loops.
    public static int GONE_READINGS = 3;               // (no longer used - see GONE_MS)
    public static double GONE_MS = 120;                // CHANGED 12/18: must look gone this long before the ball counts as gone
    public static double SPLIT_CM = 0.4;               // CHANGED 12/18: was 1.0. Dip between two touching balls
    public static double SPLIT_MAX_MS = 400;           // CHANGED 12/18: was 150. The dip must be quicker than this. 0 = never split
    // NEW 12/18: a HOLE in a Nectar can make the reading jump from ~1.5 to ~3.0 and back, which is a
    // 1.5 dip. So for a Nectar-sized ball the dip must be bigger before it counts as a new ball.
    // (Guess - check with two touching Nectar in ColorSensorTest's LAST GROUP trace.)
    public static double NECTAR_SPLIT_CM = 1.8;

    // ---- Color (hue 0 to 360) ----
    public static double YELLOW_HUE_MIN = 35, YELLOW_HUE_MAX = 100;   // Pollen
    public static double BLUE_HUE_MIN = 170, BLUE_HUE_MAX = 260;      // blue Nectar
    public static double RED_HUE_LOW_START = 330, RED_HUE_HIGH_END = 30;   // red wraps around 0
    public static double MIN_SATURATION = 0.25;        // weaker color than this isn't trusted
    public static float GAIN = 4.0f;                   // CHANGED 12/18: 4 tested better than 2

    // NEW 12/18 (2nd version): ---- Color by GREEN / RED ratio ----
    // This sensor sees a lot of green, so the measured numbers (12/18) were:
    //   Pollen: green/red about 1.6 - 1.8        Red Nectar: green/red about 0.65 - 0.85
    // One split value sits between them. Readings too close to the split (DEAD_BAND) don't vote.
    // Easiest way to set it: ColorSensorTest -> B (Pollen sample), X (Nectar sample), Y (apply).
    // CHANGED 12/18: set with B / X / Y on the robot: Pollen sample 1.60, Nectar sample 0.78
    public static double COLOR_SPLIT_GR = 1.19;        // below = red Nectar, above = Pollen
    public static double COLOR_DEAD_BAND = 0.20;       // +/- this around the split = "not sure", no vote
    // NEW 12/18: only readings taken near this ball's CLOSEST point decide its color. Readings from
    // when it was just arriving or leaving (mostly background/edge) are ignored. This adapts to each
    // ball: a Nectar at 1.5 uses readings up to 2.3; an off-center Pollen at 4.1 uses up to 4.9.
    public static double COLOR_WINDOW_CM = 0.8;
    public static boolean USE_RATIOS = true;           // false = use the hue ranges above (old way)
    // Blue Nectar is UNTESTED (no blue balls yet): blue if blue is this many times bigger than red and green.
    public static double BLUE_MIN_RATIO = 1.10;
    // If a channel maxes out ("clipped"), the colors are wrong. Those readings are skipped.
    // If the test shows MAXED OUT a lot, lower GAIN.
    public static double CLIP_LEVEL = 0.98;
    public static double MIN_BRIGHTNESS = 0.002;       // CHANGED 12/18: darker than this = no reliable color

    // ---- Live display only ----
    public static int STABLE_READINGS = 3;

    public enum BallType { NONE, POLLEN, RED_NECTAR, BLUE_NECTAR, NECTAR, UNKNOWN }

    /** One thing that went past the sensor: a counted ball, or something rejected. */
    public static class BallRecord {
        public final int number;                    // order seen (counted and rejected both get a number)
        public final boolean counted;               // NEW 12/18: true = a real ball, false = rejected
        public final String reason;                 // NEW 12/18: why it was rejected ("" if counted)
        public final BallType type;                 // final answer (POLLEN / RED_NECTAR / BLUE_NECTAR / UNKNOWN)
        public final BallType colorType;            // what the color alone said
        public final boolean nectarSize;            // what the size alone said
        public final double hue;                    // hue of the strongest-color reading
        public final double greenOverRed;           // NEW 12/18: AVERAGE green/red while it was under the sensor
        public final double bestSat;                // strongest color seen
        public final int colorReadings;             // readings that matched a ball color
        public final double closestCm;
        public final double secondsAfterPrevious;   // -1 for the first one

        BallRecord(int number, boolean counted, String reason, BallType type, BallType colorType,
                   boolean nectarSize, double hue, double greenOverRed, double bestSat, int colorReadings,
                   double closestCm, double secondsAfterPrevious) {
            this.greenOverRed = greenOverRed;
            this.number = number;
            this.counted = counted;
            this.reason = reason;
            this.type = type;
            this.colorType = colorType;
            this.nectarSize = nectarSize;
            this.hue = hue;
            this.bestSat = bestSat;
            this.colorReadings = colorReadings;
            this.closestCm = closestCm;
            this.secondsAfterPrevious = secondsAfterPrevious;
        }
    }

    private final NormalizedColorSensor colorSensor;
    private final DistanceSensor distanceSensor;

    // Live readings
    private double distanceCm = 0, rawDistanceCm = 0;
    private final float[] hsv = new float[3];
    private double cr = 0, cg = 0, cb = 0;            // NEW 12/18: color channels as decimals (more precise)
    private NormalizedRGBA rgba;
    private BallType liveType = BallType.NONE, steadyType = BallType.NONE, candidateType = BallType.NONE;
    private int candidateCount = 0;

    // Hole filter
    private final double[] recentCm = new double[7];
    private int recentCount = 0, recentIndex = 0;

    // The thing under the sensor right now
    private boolean present = false;
    private int readings = 0;                    // loops it has been there
    private double closestCm = 99;
    private int goneCount = 0;
    private long goneStartMs = 0;                    // NEW 12/18
    private boolean risingSeen = false;
    private long riseStartMs = 0;
    private double peakCm = 0;
    // CHANGED 12/18: every color reading of this ball is kept: {distance, type, green/red}
    private final List<double[]> samples = new ArrayList<>();
    private double bestSat = 0, hueAtBest = 0;
    private boolean counted = false;             // NEW 12/18: has this one been confirmed as a ball yet?

    // Totals
    private int ballsEntered = 0;                // confirmed balls (use this for "robot is full")
    private int rejectedCount = 0;               // NEW 12/18
    private int recordNumber = 0;
    private long lastDoneMs = -1;
    private final List<BallRecord> history = new ArrayList<>();

    public BallSensor(HardwareMap hardwareMap) {
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, SENSOR_NAME);
        distanceSensor = (DistanceSensor) colorSensor;   // the V3 does both
        colorSensor.setGain(GAIN);
    }

    /** Read the sensor and track balls. Call once per loop. */
    public void update() {
        colorSensor.setGain(GAIN);
        rgba = colorSensor.getNormalizedColors();
        // CHANGED 12/18: use the decimal channel values directly. The old way rounded them to
        // whole numbers first, which made dim colors (low gain) jumpy and less accurate.
        cr = rgba.red;
        cg = rgba.green;
        cb = rgba.blue;
        rgbToHsv(cr, cg, cb, hsv);
        rawDistanceCm = distanceSensor.getDistance(DistanceUnit.CM);
        if (Double.isNaN(rawDistanceCm)) rawDistanceCm = 99;
        distanceCm = filteredDistance(rawDistanceCm);

        updateLiveDisplay();

        boolean close = distanceCm < BALL_PRESENT_CM;
        if (!present) {
            if (close) {
                // NEW 12/18: start a new trace for this group of balls (for diagnosing)
                trace.setLength(0);
                traceBalls = 0;
                startNew();
                traceAdd("");
            }
        } else if (distanceCm > BALL_GONE_CM) {
            if (goneCount == 0) goneStartMs = System.currentTimeMillis();   // NEW 12/18
            goneCount++;
            traceAdd("");
            if (System.currentTimeMillis() - goneStartMs >= GONE_MS) {      // CHANGED 12/18: time, not loops
                finish();
                present = false;
                lastTrace = trace.toString();             // NEW 12/18
                lastTraceBalls = traceBalls;
            }
        } else if (goneCount > 0 && distanceCm < BALL_PRESENT_CM) {
            // NEW 12/18 (2nd fix): it read EMPTY for a moment (shorter than GONE_MS), then a ball
            // came back. That empty moment was the gap between two balls, so this is a new ball.
            // Before this fix, that gap was ignored and two back-to-back balls counted as one.
            finish();
            startNew();                                       // also resets goneCount
            traceAdd("|");
        } else {
            goneCount = 0;
            double split = isNectarSize() ? NECTAR_SPLIT_CM : SPLIT_CM;   // NEW 12/18
            if (distanceCm > closestCm + split) {             // moving away from the closest point
                if (!risingSeen) {
                    riseStartMs = System.currentTimeMillis();
                    peakCm = distanceCm;    // FIXED 12/18: start the peak fresh (it used to keep an old value)
                }
                risingSeen = true;
                peakCm = Math.max(peakCm, distanceCm);
            }
            boolean cameBack = risingSeen && distanceCm < peakCm - split;
            boolean quickDip = (System.currentTimeMillis() - riseStartMs) <= SPLIT_MAX_MS;
            if (cameBack && quickDip) {
                finish();                                     // quick dip = gap between two touching balls
                startNew();
                traceAdd("|");                                // NEW 12/18: mark where it split
            } else {
                traceAdd("");
                if (cameBack) {                               // slow dip = a hole, same ball
                    risingSeen = false;
                    peakCm = distanceCm;
                }
                addReading();
            }
        }
    }

    // ================= NEW 12/18: distance trace (for diagnosing extra/missed counts) =================
    // Every reading from when something arrives until it's fully gone. "|" = where it decided a NEW
    // touching ball started. Lets us see what two Pollen side by side really look like to the sensor.
    private final StringBuilder trace = new StringBuilder();
    private int traceBalls = 0;
    private String lastTrace = "";
    private int lastTraceBalls = 0;

    private void traceAdd(String mark) {
        trace.append(mark).append(String.format("%.1f ", distanceCm));
        // CHANGED 12/18: keep the LAST part of a long trace instead of the first part,
        // so the end (where the second ball shows up) is never cut off.
        if (trace.length() > 600) trace.delete(0, trace.length() - 600);
    }

    /** NEW 12/18: readings from the last group of balls ("|" = split into a new ball). */
    public String getLastTrace() { return lastTrace; }
    /** NEW 12/18: how many records that last group produced. */
    public int getLastTraceBalls() { return lastTraceBalls; }

    // ================= Per-ball tracking =================

    private void startNew() {
        present = true;
        readings = 0;
        goneCount = 0;
        risingSeen = false;
        peakCm = distanceCm;
        closestCm = distanceCm;
        samples.clear();
        bestSat = 0;
        hueAtBest = hsv[0];
        counted = false;
        addReading();
    }

    private void addReading() {
        readings++;
        if (distanceCm < closestCm) closestCm = distanceCm;

        if (distanceCm < CLASSIFY_CM) {
            BallType t = classifyNow();                    // CHANGED 12/18
            if (hsv[1] > bestSat) {
                bestSat = hsv[1];
                hueAtBest = hsv[0];
            }
            samples.add(new double[] {distanceCm, t.ordinal(), greenOverRed()});   // CHANGED 12/18
        }

        // NEW 12/18: count it as soon as size and color agree (a ball sitting here gets counted too)
        if (!counted && rejectReason().isEmpty()) {
            counted = true;
            ballsEntered++;
        }
    }

    private void finish() {
        traceBalls++;                                    // NEW 12/18
        long now = System.currentTimeMillis();
        double gap = lastDoneMs < 0 ? -1 : (now - lastDoneMs) / 1000.0;
        lastDoneMs = now;
        recordNumber++;

        String reason = counted ? "" : rejectReason();
        if (!counted) rejectedCount++;
        history.add(new BallRecord(recordNumber, counted, reason, counted ? currentType() : BallType.UNKNOWN,
                colorWinner(), isNectarSize(), hueAtBest, windowAverageGR(), bestSat,
                windowColorCount(), closestCm, gap));
        if (history.size() > 50) history.remove(0);
    }

    // ================= Size + color decision (NEW 12/18) =================

    private boolean isNectarSize() {
        return closestCm < NECTAR_CLOSER_THAN_CM;
    }

    /** Which ball color has won, if it has been read often enough. UNKNOWN if not. */
    private BallType colorWinner() {
        // CHANGED 12/18: only readings near this ball's closest point vote, one vote each
        int pollen = 0, red = 0, blue = 0;
        for (double[] smp : samples) {
            if (smp[0] > closestCm + COLOR_WINDOW_CM) continue;
            int t = (int) smp[1];
            if (t == BallType.POLLEN.ordinal()) pollen++;
            else if (t == BallType.RED_NECTAR.ordinal()) red++;
            else if (t == BallType.BLUE_NECTAR.ordinal()) blue++;
        }
        BallType best = BallType.UNKNOWN;
        int bestCount = MIN_COLOR_READINGS - 1;
        if (pollen > bestCount) { best = BallType.POLLEN; bestCount = pollen; }
        if (red > bestCount) { best = BallType.RED_NECTAR; bestCount = red; }
        if (blue > bestCount) { best = BallType.BLUE_NECTAR; }
        return best;
    }

    /** NEW 12/18: how many clear color readings were near the closest point. */
    private int windowColorCount() {
        int n = 0;
        for (double[] smp : samples) {
            if (smp[0] <= closestCm + COLOR_WINDOW_CM && (int) smp[1] != BallType.UNKNOWN.ordinal()) n++;
        }
        return n;
    }

    /** NEW 12/18: average green/red of the readings near the closest point (for tuning). */
    private double windowAverageGR() {
        double sum = 0;
        int n = 0;
        for (double[] smp : samples) {
            if (smp[0] <= closestCm + COLOR_WINDOW_CM) { sum += smp[2]; n++; }
        }
        return n > 0 ? sum / n : 0;
    }

    /**
     * "" if this is a valid ball so far, otherwise why not.
     * CHANGED 12/18: a Nectar-sized ball that isn't yellow counts as a Nectar even if its color
     * wasn't clear. Size is very reliable for Nectar (1.5 vs Pollen 3.0), and missing a real ball
     * could mean taking a 5th one (penalty). This also covers blue Nectar before it's been tuned.
     */
    private String rejectReason() {
        if (readings < MIN_BALL_READINGS) return "only there a moment";
        BallType color = colorWinner();
        if (color == BallType.POLLEN && isNectarSize()) return "yellow but too close for a Pollen";
        if (color == BallType.UNKNOWN) {
            if (isNectarSize()) return "";                      // Nectar-sized, not yellow: it's a Nectar
            return REQUIRE_BALL_COLOR ? "no clear ball color" : "";
        }
        return "";
    }

    /** The decided type of the current ball (only meaningful once counted). */
    private BallType currentType() {
        BallType color = colorWinner();
        if (color == BallType.RED_NECTAR || color == BallType.BLUE_NECTAR) return color;
        if (color == BallType.POLLEN) return BallType.POLLEN;
        // REQUIRE_BALL_COLOR is off and there's no clear color: go by size
        return isNectarSize() ? BallType.NECTAR : BallType.POLLEN;
    }

    /** NEW 12/18: classify the current reading (ratios by default, hue if USE_RATIOS is false). */
    private BallType classifyNow() {
        return USE_RATIOS ? classifyRatios(cr, cg, cb) : classify(hsv[0], hsv[1]);
    }

    /** CHANGED 12/18: color by green/red ratio. UNKNOWN if too dark, maxed out, or too close to the split. */
    public static BallType classifyRatios(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b));
        if (max < MIN_BRIGHTNESS) return BallType.UNKNOWN;
        if (max >= CLIP_LEVEL) return BallType.UNKNOWN;                  // maxed out: colors unreliable
        if (b >= BLUE_MIN_RATIO * Math.max(r, g)) return BallType.BLUE_NECTAR;   // untested
        if (r <= 0) return BallType.UNKNOWN;
        double gr = g / r;
        if (gr < COLOR_SPLIT_GR - COLOR_DEAD_BAND) return BallType.RED_NECTAR;
        if (gr > COLOR_SPLIT_GR + COLOR_DEAD_BAND) return BallType.POLLEN;
        return BallType.UNKNOWN;                                         // too close to call: don't guess
    }

    private double greenOverRed() {
        return cr > 0 ? cg / cr : 0;
    }

    /** NEW 12/18: hue/saturation/brightness from decimal channels (no rounding). */
    private static void rgbToHsv(double r, double g, double b, float[] out) {
        double max = Math.max(r, Math.max(g, b)), min = Math.min(r, Math.min(g, b));
        double d = max - min, h;
        if (d <= 0) h = 0;
        else if (max == r) h = 60 * (((g - b) / d) % 6);
        else if (max == g) h = 60 * (((b - r) / d) + 2);
        else h = 60 * (((r - g) / d) + 4);
        if (h < 0) h += 360;
        out[0] = (float) h;
        out[1] = (float) (max > 0 ? d / max : 0);
        out[2] = (float) max;
    }

    public static BallType classify(double hue, double saturation) {
        if (saturation < MIN_SATURATION) return BallType.UNKNOWN;
        if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) return BallType.POLLEN;
        if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX) return BallType.BLUE_NECTAR;
        if (hue >= RED_HUE_LOW_START || hue <= RED_HUE_HIGH_END) return BallType.RED_NECTAR;
        return BallType.UNKNOWN;
    }

    // ================= Helpers =================

    private double filteredDistance(double raw) {
        recentCm[recentIndex] = raw;
        recentIndex = (recentIndex + 1) % recentCm.length;
        recentCount = Math.min(recentCount + 1, recentCm.length);
        int n = Math.max(1, Math.min(FILTER_SIZE, recentCount));
        double[] last = new double[n];
        for (int i = 0; i < n; i++) {
            last[i] = recentCm[(recentIndex - 1 - i + recentCm.length * 2) % recentCm.length];
        }
        Arrays.sort(last);
        return last[n / 2];
    }

    private void updateLiveDisplay() {
        if (distanceCm < CLASSIFY_CM) liveType = classifyNow();   // CHANGED 12/18
        else liveType = distanceCm < BALL_PRESENT_CM ? BallType.UNKNOWN : BallType.NONE;
        if (liveType == candidateType) candidateCount++;
        else { candidateType = liveType; candidateCount = 1; }
        if (candidateCount >= STABLE_READINGS) steadyType = candidateType;
    }

    // ================= Results =================

    /** True while something is under the sensor (not necessarily a confirmed ball yet). */
    public boolean isBallPresent() { return present; }

    /** NEW 12/18: true once the thing under the sensor has been confirmed as a ball. */
    public boolean isCurrentConfirmed() { return present && counted; }

    /** Type of the ball under the sensor. NONE if nothing; UNKNOWN while still checking. */
    public BallType getCurrentBallType() {
        if (!present) return BallType.NONE;
        return counted ? currentType() : BallType.UNKNOWN;
    }

    /** CHANGED 12/18: confirmed balls only. Use this for "robot is full". */
    public int getBallsEntered() { return ballsEntered; }
    /** NEW 12/18: how many things were rejected (not counted). */
    public int getRejectedCount() { return rejectedCount; }
    /** Things that have fully gone past (counted and rejected). */
    public int getBallCount() { return recordNumber; }
    public List<BallRecord> getHistory() { return history; }

    public BallType getLiveType() { return liveType; }
    public BallType getSteadyType() { return steadyType; }
    public double getDistanceCm() { return distanceCm; }
    public double getRawDistanceCm() { return rawDistanceCm; }
    public double getHue() { return hsv[0]; }
    // NEW 12/18: raw channels and ratios for tuning
    public double getRed() { return cr; }
    public double getGreen() { return cg; }
    public double getBlue() { return cb; }
    public double getGreenOverRed() { return greenOverRed(); }
    public boolean isClipped() { return Math.max(cr, Math.max(cg, cb)) >= CLIP_LEVEL; }
    public double getSaturation() { return hsv[1]; }
    public double getBrightness() { return hsv[2]; }
    public NormalizedRGBA getRgba() { return rgba; }

    public void resetCount() {
        ballsEntered = (present && counted) ? 1 : 0;
        rejectedCount = 0;
        recordNumber = 0;
        lastDoneMs = -1;
        history.clear();
    }
}