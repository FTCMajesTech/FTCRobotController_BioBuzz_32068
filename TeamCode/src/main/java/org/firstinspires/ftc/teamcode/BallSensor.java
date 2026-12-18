package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/17: REV Color Sensor V3 at the shooter entrance.
// Tells if a ball is there, what kind it is, and counts balls as they go past.
// =====================================================================================

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * Call update() once every loop.
 *
 * How a ball is detected:
 *   - The sensor measures distance. Closer than BALL_PRESENT_CM = a ball is in front of it.
 *   - CHANGED 12/17: every reading while the ball is close enough votes for a color, and
 *     stronger colors count more. The winner is decided once the ball has gone past.
 *   - Two balls touching: where two round balls meet there's a dip, so the distance gets
 *     bigger and then smaller again. If it rises SPLIT_CM from the closest point and then
 *     drops SPLIT_CM again (without going past BALL_GONE_CM), that's a second ball.
 *
 * All the settings below are starting guesses. Tune them with ColorSensorTest.
 */
public class BallSensor {

    public static String SENSOR_NAME = "colorsensor";

    // ---- Distance settings (cm) ----
    // CHANGED 12/17: new starting guesses for the sensor above the intake, pointing down
    // (about 8-9 cm to the intake ramp, Pollen top about 2 cm away). Fine-tune in ColorSensorTest.
    // CHANGED 12/17 (2nd time): measured on the robot - Nectar gets to about 1 in (2.5 cm) from the
    // sensor, Pollen about 2 in (5 cm), empty intake ramp about 3.5 in (9 cm).
    public static double BALL_PRESENT_CM = 6.5;   // closer than this = ball present
    public static double BALL_GONE_CM = 7.5;      // farther than this = ball gone (a bit bigger, so it doesn't flicker)
    // NEW 12/17: Nectar is bigger, so it comes much closer to the sensor than Pollen does.
    // If a ball's CLOSEST point is nearer than this, it's a Nectar. Otherwise it's a Pollen.
    // This is quicker and more reliable than color for a fast ball. Color then only decides red vs blue.
    public static double NECTAR_CLOSER_THAN_CM = 3.8;
    public static boolean USE_SIZE = true;        // false = decide by color only (the old way)
    // NEW 12/17: the balls are wiffle balls. When a HOLE passes under the sensor, that one reading
    // looks much farther away (and the color looks washed out). These two settings stop a hole
    // from looking like "the ball left" or "a new ball":
    public static int FILTER_SIZE = 3;            // use the middle value of the last 3 distance readings
    public static int GONE_READINGS = 3;          // must look "gone" this many loops in a row before the ball counts as gone
    // NEW 12/17: only trust the COLOR when the ball is this close. At the edge of a ball the sensor
    // sees part ball, part background, which can look yellow for a moment.
    public static double CLASSIFY_CM = 6.5;       // CHANGED 12/17: read color whenever a ball is there (Pollen is ~5 cm away)
    // NEW 12/17: the same type must be read this many loops in a row before we believe it
    public static int STABLE_READINGS = 3;
    public static double SPLIT_CM = 1.0;          // size of the dip between two touching balls (CHANGED 12/17: was 0.6)

    // ---- Color settings (hue, 0 to 360 degrees) ----
    public static double YELLOW_HUE_MIN = 35, YELLOW_HUE_MAX = 100;   // Pollen
    public static double BLUE_HUE_MIN = 170, BLUE_HUE_MAX = 260;      // blue Nectar
    // Red wraps around 0: red is above RED_HUE_LOW_START or below RED_HUE_HIGH_END
    public static double RED_HUE_LOW_START = 330, RED_HUE_HIGH_END = 30;
    public static double MIN_SATURATION = 0.25;   // below this the color is too washed out to trust

    public static float GAIN = 2.0f;              // sensor brightness boost

    // CHANGED 12/17: added NECTAR = Nectar-sized, but the color wasn't clear enough to say red or blue
    public enum BallType { NONE, POLLEN, RED_NECTAR, BLUE_NECTAR, NECTAR, UNKNOWN }

    /** One ball that went past the sensor. */
    public static class BallRecord {
        public final int number;
        public final BallType type;                 // CHANGED 12/17: final answer (size + color)
        public final BallType colorType;            // NEW 12/17: what the color alone said
        public final boolean nectarSize;            // NEW 12/17: what the size alone said
        public final double hue;                    // CHANGED 12/17: hue of the strongest-color reading
        public final double bestSat;                // NEW 12/17: strongest color (saturation) seen on this ball
        public final int colorReadings;             // NEW 12/17: how many usable color readings this ball got
        public final double closestCm;
        public final double secondsAfterPrevious;   // time since the previous ball finished passing. -1 for the first ball
        BallRecord(int number, BallType type, BallType colorType, boolean nectarSize, double hue,
                   double bestSat, int colorReadings, double closestCm, double secondsAfterPrevious) {
            this.number = number;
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
    private double distanceCm = 0;
    private final float[] hsv = new float[3];
    private NormalizedRGBA rgba;
    private BallType liveType = BallType.NONE;     // CHANGED 12/17: this single reading
    private BallType steadyType = BallType.NONE;   // NEW 12/17: same type STABLE_READINGS times in a row
    private BallType candidateType = BallType.NONE;
    private int candidateCount = 0;

    // Ball tracking
    private boolean ballPresent = false;
    private double closestCm = 99;
    private boolean risingSeen = false;   // has the distance risen since this ball's closest point?
    private double peakCm = 0;            // farthest point since then (top of the dip)
    // NEW 12/17: color votes for the ball going past right now
    private double votePollen = 0, voteRed = 0, voteBlue = 0;
    private int colorReadings = 0;
    private double bestSat = 0, hueAtBest = 0;
    private long lastBallDoneMs = -1;
    private int ballCount = 0;
    // NEW 12/17: hole filtering and arrival counting
    private final double[] recentCm = new double[7];
    private int recentCount = 0, recentIndex = 0;
    private double rawDistanceCm = 0;
    private int goneCount = 0;
    private int ballsEntered = 0;   // counted when a ball ARRIVES (a ball can sit under the sensor when full)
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
        Color.colorToHSV(rgba.toColor(), hsv);
        rawDistanceCm = distanceSensor.getDistance(DistanceUnit.CM);
        if (Double.isNaN(rawDistanceCm)) rawDistanceCm = 99;   // nothing in range
        distanceCm = filteredDistance(rawDistanceCm);          // NEW 12/17: ignores single hole readings

        boolean close = distanceCm < BALL_PRESENT_CM;
        // CHANGED 12/17: color only counts when the ball is really close
        if (distanceCm < CLASSIFY_CM) {
            liveType = classify(hsv[0], hsv[1]);
        } else {
            liveType = close ? BallType.UNKNOWN : BallType.NONE;   // ball there, but not close enough to read yet
        }
        // NEW 12/17: only change the steady answer after STABLE_READINGS matching readings
        if (liveType == candidateType) {
            candidateCount++;
        } else {
            candidateType = liveType;
            candidateCount = 1;
        }
        if (candidateCount >= STABLE_READINGS) {
            steadyType = candidateType;
        }

        if (!ballPresent) {
            if (close) startBall();
        } else if (distanceCm > BALL_GONE_CM) {
            // CHANGED 12/17: must look gone several loops in a row (a hole can look "gone" for a moment)
            goneCount++;
            if (goneCount >= GONE_READINGS) {
                finishBall();                       // gap after the ball: it's gone
                ballPresent = false;
            }
        } else {
            goneCount = 0;
            // Moving away from the closest point: could be the ball leaving, OR the dip
            // between two touching balls. We only know it's a dip if it gets close again.
            if (distanceCm > closestCm + SPLIT_CM) {
                risingSeen = true;
                peakCm = Math.max(peakCm, distanceCm);
            }
            if (risingSeen && distanceCm < peakCm - SPLIT_CM) {
                finishBall();                       // it came close again: a new touching ball
                startBall();                        // (this reading belongs to the NEW ball)
            } else {
                if (distanceCm < closestCm) closestCm = distanceCm;
                addVote();   // CHANGED 12/17: every reading of this ball gets a vote, not just one
            }
        }
    }

    private void startBall() {
        ballPresent = true;
        ballsEntered++;     // NEW 12/17
        goneCount = 0;      // NEW 12/17
        risingSeen = false;
        peakCm = distanceCm;
        closestCm = distanceCm;
        // NEW 12/17: start a fresh vote for this ball
        votePollen = voteRed = voteBlue = 0;
        colorReadings = 0;
        bestSat = 0;
        hueAtBest = hsv[0];
        addVote();
    }

    /**
     * NEW 12/17: a fast ball only gives a few readings, and some are blurry (part ball, part
     * background). So each reading close enough to trust votes for a type, and stronger colors
     * (higher saturation) count more. The type with the most votes wins when the ball has passed.
     */
    private void addVote() {
        if (distanceCm >= CLASSIFY_CM) return;
        if (hsv[1] > bestSat) {
            bestSat = hsv[1];
            hueAtBest = hsv[0];
        }
        BallType t = classify(hsv[0], hsv[1]);
        if (t == BallType.UNKNOWN) return;
        colorReadings++;
        double weight = hsv[1];
        if (t == BallType.POLLEN) votePollen += weight;
        else if (t == BallType.RED_NECTAR) voteRed += weight;
        else if (t == BallType.BLUE_NECTAR) voteBlue += weight;
    }

    private BallType voteWinner() {
        if (colorReadings == 0) return BallType.UNKNOWN;
        if (votePollen >= voteRed && votePollen >= voteBlue) return BallType.POLLEN;
        return voteRed >= voteBlue ? BallType.RED_NECTAR : BallType.BLUE_NECTAR;
    }

    private void finishBall() {
        long now = System.currentTimeMillis();
        double gapSec = lastBallDoneMs < 0 ? -1 : (now - lastBallDoneMs) / 1000.0;
        lastBallDoneMs = now;
        ballCount++;
        BallType colorType = voteWinner();
        boolean nectarSize = closestCm < NECTAR_CLOSER_THAN_CM;
        BallType type = decideType(nectarSize, colorType);
        history.add(new BallRecord(ballCount, type, colorType, nectarSize, hueAtBest, bestSat,
                colorReadings, closestCm, gapSec));
    }

    /** NEW 12/17: size decides Pollen vs Nectar, color decides red vs blue. */
    private static BallType decideType(boolean nectarSize, BallType colorType) {
        if (!USE_SIZE) return colorType;
        if (nectarSize) {
            return (colorType == BallType.RED_NECTAR || colorType == BallType.BLUE_NECTAR)
                    ? colorType : BallType.NECTAR;
        }
        return BallType.POLLEN;
    }

    /** NEW 12/17: middle value of the last FILTER_SIZE readings. One odd reading (a hole) can't win. */
    private double filteredDistance(double raw) {
        recentCm[recentIndex] = raw;
        recentIndex = (recentIndex + 1) % recentCm.length;
        recentCount = Math.min(recentCount + 1, recentCm.length);
        int n = Math.max(1, Math.min(FILTER_SIZE, recentCount));
        double[] last = new double[n];
        for (int i = 0; i < n; i++) {
            last[i] = recentCm[(recentIndex - 1 - i + recentCm.length * 2) % recentCm.length];
        }
        java.util.Arrays.sort(last);
        return last[n / 2];
    }

    public static BallType classify(double hue, double saturation) {
        if (saturation < MIN_SATURATION) return BallType.UNKNOWN;
        if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) return BallType.POLLEN;
        if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX) return BallType.BLUE_NECTAR;
        if (hue >= RED_HUE_LOW_START || hue <= RED_HUE_HIGH_END) return BallType.RED_NECTAR;
        return BallType.UNKNOWN;
    }

    // ---- Results ----
    public boolean isBallPresent() { return ballPresent; }
    /** NEW 12/17: raw distance before hole filtering, for testing. */
    public double getRawDistanceCm() { return rawDistanceCm; }
    /** NEW 12/17: balls counted when they ARRIVE. Use this for "robot is full". */
    public int getBallsEntered() { return ballsEntered; }
    /** NEW 12/17: best guess for the ball under the sensor right now (it may be sitting still). */
    public BallType getCurrentBallType() {
        if (!ballPresent) return BallType.NONE;
        return decideType(closestCm < NECTAR_CLOSER_THAN_CM, voteWinner());
    }
    public BallType getLiveType() { return liveType; }
    /** NEW 12/17: the type we trust (same reading several loops in a row). Use this for decisions. */
    public BallType getSteadyType() { return steadyType; }
    public double getDistanceCm() { return distanceCm; }
    public double getHue() { return hsv[0]; }
    public double getSaturation() { return hsv[1]; }
    public double getBrightness() { return hsv[2]; }
    public NormalizedRGBA getRgba() { return rgba; }
    public int getBallCount() { return ballCount; }
    public List<BallRecord> getHistory() { return history; }

    public void resetCount() {
        ballCount = 0;
        ballsEntered = ballPresent ? 1 : 0;   // NEW 12/17
        lastBallDoneMs = -1;
        history.clear();
    }
}