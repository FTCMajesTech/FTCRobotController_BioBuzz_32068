package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/14: Limelight + tilt servo. Finds our alliance's HIVE AprilTags and
// reports where the upward CELL is (left/right angle and distance).
// =====================================================================================

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/**
 * BIOBUZZ AprilTags (Competition Manual 9.9):
 *   36h11 family, 3.25 in tags, 4 tags per CELL, stuck on the BOTTOM of each CELL.
 *   Red CELLS:  30-33 and 34-37.   Blue CELLS: 38-41 and 42-45.
 *   The tags move with the CELLS when the HIVE tips, so the "target" is whichever of
 *   our two CELLS is currently up. It's the one that appears highest in the camera image.
 *
 * Call update() once every loop, then read the getTarget...() values.
 */
public class Vision {

    // ---- Hardware names (must match the Driver Station robot configuration) ----
    public static String LIMELIGHT_NAME = "limelight";
    public static String TILT_SERVO_NAME = "limeservo";   // CHANGED 12/14: matches the Driver Station config

    // NEW 12/14: the Limelight is mounted upside down on purpose. That flips its left/right (tx)
    // and up/down (ty) readings, so we flip them back here. Leave the Limelight's own
    // Orientation setting on NORMAL, or they get flipped twice.
    public static boolean CAMERA_UPSIDE_DOWN = true;

    // ---- Limelight pipelines (slots set up in the Limelight web page) ----
    public static int APRILTAG_PIPELINE = 0;

    // ---- Tilt servo positions (FIND THESE with LimelightTagTest) ----
    // CHANGED 12/14: measured on the robot. LOWER number = camera tilts UP.
    public static double TILT_AIM = 0.41;     // CHANGED 12/14: 0.41 sees the tags at close, medium and far spots
    public static double TILT_MIN = 0.41;     // highest the camera can point (smallest servo number)
    public static double TILT_MAX = 0.69;     // lowest the camera can point (largest servo number)

    // NEW 12/14: ---- Tag layout on each CELL sticker (measured on the field) ----
    // The 4 tags sit in one row: [base] [base+1] | bar | [base+2] [base+3]
    // e.g. red: 30 | 31 || 32 | 33. Distances are center to center, in inches.
    public static double TAG_INNER_GAP = 5.0;     // 31 to 32 (across the HIVE's middle bar)
    public static double TAG_OUTER_SPACING = 3.75; // 30 to 31 and 32 to 33 (confirmed 12/14)
    public static boolean USE_MIDDLE_PAIR = true;  // NEW 12/14: aim on the 2 middle tags when both are visible

    public enum Alliance { RED, BLUE }

    private final Limelight3A limelight;
    private final Servo tiltServo;

    private Alliance alliance = Alliance.RED;
    private double tiltPosition = TILT_AIM;

    // ---- Latest results ----
    private boolean hasTarget = false;
    private int targetCellBaseId = -1;      // 30, 34, 38 or 42
    private int targetTagsSeen = 0;         // how many of that CELL's 4 tags were seen
    private double targetTxDeg = 0;         // left/right angle to the CELL (+ = target is to the right)
    private double targetTyDeg = 0;         // up/down angle to the CELL (+ = target is above center)
    private double targetDistanceIn = 0;    // straight-line distance from the camera lens to the tags, inches
    private double stalenessMs = 0;
    private LLResult lastResult = null;

    public Vision(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        tiltServo = hardwareMap.get(Servo.class, TILT_SERVO_NAME);

        limelight.setPollRateHz(100);               // ask for new results up to 100 times a second
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();                          // results are never valid without start()

        setTilt(TILT_AIM);
    }

    // ================= Settings =================

    public void setAlliance(Alliance alliance) { this.alliance = alliance; }
    public Alliance getAlliance() { return alliance; }

    /** Point the camera up at the HIVE and use the AprilTag pipeline. */
    public void aimMode() {
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        setTilt(TILT_AIM);
    }

    /** NEW 12/14: tilt the camera up (positive) or down (negative) by a servo step. Lower number = up. */
    public void tiltBy(double upStep) {
        setTilt(tiltPosition - upStep);
    }

    public void setTilt(double position) {
        tiltPosition = Range.clip(position, TILT_MIN, TILT_MAX);
        tiltServo.setPosition(tiltPosition);
    }

    public double getTilt() { return tiltPosition; }

    public void stop() { limelight.stop(); }

    // ================= Run every loop =================

    public void update() {
        hasTarget = false;
        targetCellBaseId = -1;
        targetTagsSeen = 0;

        LLResult result = limelight.getLatestResult();
        lastResult = result;
        if (result == null || !result.isValid()) {
            return;
        }
        stalenessMs = result.getStaleness();

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            return;
        }

        // Our two CELLS
        int firstCell = (alliance == Alliance.RED) ? 30 : 38;
        int secondCell = firstCell + 4;

        CellFit a = fitCell(tags, firstCell);
        CellFit b = fitCell(tags, secondCell);

        // If we can see both of our CELLS, the upward one appears higher in the image (bigger ty)
        CellFit best;
        if (a.count > 0 && b.count > 0) {
            best = (a.centerTy >= b.centerTy) ? a : b;
        } else if (a.count > 0) {
            best = a;
        } else if (b.count > 0) {
            best = b;
        } else {
            return;   // tags in view, but none are ours
        }

        hasTarget = true;
        targetCellBaseId = best.baseId;
        targetTagsSeen = best.count;
        // CHANGED 12/14: these are now the CELL CENTER (middle of the row, on the bar),
        // worked out from whichever tags are visible, instead of a plain average.
        targetTxDeg = best.centerTx;
        targetTyDeg = best.centerTy;
        targetDistanceIn = best.centerDistance;
    }

    // ================= Results =================

    public boolean hasTarget() { return hasTarget; }
    public int getTargetCellBaseId() { return targetCellBaseId; }
    public int getTargetTagsSeen() { return targetTagsSeen; }
    public double getTargetTxDeg() { return targetTxDeg; }
    public double getTargetTyDeg() { return targetTyDeg; }
    public double getTargetDistanceIn() { return targetDistanceIn; }
    public double getStalenessMs() { return stalenessMs; }

    /** The raw Limelight result, for test telemetry. May be null. */
    public LLResult getLastResult() { return lastResult; }

    /** NEW 12/14: one tag's left/right angle, corrected for the upside-down camera. + = tag is to the right. */
    public static double tagTx(LLResultTypes.FiducialResult tag) {
        return CAMERA_UPSIDE_DOWN ? -tag.getTargetXDegrees() : tag.getTargetXDegrees();
    }

    /** NEW 12/14: one tag's up/down angle, corrected for the upside-down camera. + = tag is above center. */
    public static double tagTy(LLResultTypes.FiducialResult tag) {
        return CAMERA_UPSIDE_DOWN ? -tag.getTargetYDegrees() : tag.getTargetYDegrees();
    }

    /** Straight-line distance from the camera lens to one tag, in inches. -1 if 3D data is missing. */
    public static double tagDistanceInches(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null) return -1;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        double d = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return d > 0 ? d : -1;
    }

    // ================= Helpers =================

    // ================= CELL center (CHANGED 12/14) =================
    //
    // Each tag sits at a known spot along the row, measured from the CELL center:
    //   base: -(gap/2 + spacing)   base+1: -gap/2   base+2: +gap/2   base+3: +(gap/2 + spacing)
    // Every visible tag's value (tx, ty, or 3D position) is roughly
    //   value = centerValue + slope * (its spot along the row)
    // so we fit a straight line through the visible tags and read it at spot 0 = the center.
    // This gives the same center whether we see 2, 3 or 4 tags, and it doesn't matter
    // whether the row reads left-to-right or right-to-left from where the robot is.
    //
    // With only 1 tag visible we reuse the slope from the last time we saw 2 or more.

    private static class CellFit {
        final int baseId;
        int count = 0;
        double centerTx = 0, centerTy = 0, centerDistance = -1;
        CellFit(int baseId) { this.baseId = baseId; }
    }

    // Last good slopes for each of the 4 CELLS (index = (baseId - 30) / 4): tx, ty, x, y, z
    private final double[][] lastSlopes = new double[4][5];
    private final boolean[] haveSlopes = new boolean[4];

    private static double tagSpot(int indexInCell) {
        double half = TAG_INNER_GAP / 2.0;
        switch (indexInCell) {
            case 0: return -(half + TAG_OUTER_SPACING);
            case 1: return -half;
            case 2: return half;
            default: return half + TAG_OUTER_SPACING;
        }
    }

    private CellFit fitCell(List<LLResultTypes.FiducialResult> tags, int baseId) {
        CellFit fit = new CellFit(baseId);
        int cellIndex = (baseId - 30) / 4;

        double[] spot = new double[4];
        double[][] val = new double[4][5];   // tx, ty, x, y, z
        boolean[] has3d = new boolean[4];
        int n = 0;

        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (id < baseId || id > baseId + 3 || n >= 4) continue;
            spot[n] = tagSpot(id - baseId);
            val[n][0] = tagTx(tag);   // CHANGED 12/14: corrected for the upside-down camera
            val[n][1] = tagTy(tag);
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose != null) {
                Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
                val[n][2] = p.x;
                val[n][3] = p.y;
                val[n][4] = p.z;
                has3d[n] = (p.x * p.x + p.y * p.y + p.z * p.z) > 0;
            }
            n++;
        }
        fit.count = n;
        if (n == 0) return fit;

        // NEW 12/14: if both MIDDLE tags (base+1, base+2) are visible, use only those two.
        // They sit the same distance either side of the center, so their midpoint IS the center,
        // and the answer can't jump when an edge tag pops in or out of view.
        int mid1 = -1, mid2 = -1;
        for (int i = 0; i < n; i++) {
            if (spot[i] == tagSpot(1)) mid1 = i;
            if (spot[i] == tagSpot(2)) mid2 = i;
        }
        if (USE_MIDDLE_PAIR && mid1 >= 0 && mid2 >= 0) {
            double[] s2 = {spot[mid1], spot[mid2]};
            double[][] v2 = {val[mid1], val[mid2]};
            boolean[] h2 = {has3d[mid1], has3d[mid2]};
            spot = s2; val = v2; has3d = h2; n = 2;
        }

        // Angles: use every visible tag
        double[] txFit = lineFit(spot, val, has3d, n, 0, false, cellIndex);
        double[] tyFit = lineFit(spot, val, has3d, n, 1, false, cellIndex);
        fit.centerTx = txFit[0];
        fit.centerTy = tyFit[0];

        // 3D position: only tags with 3D data
        double[] xFit = lineFit(spot, val, has3d, n, 2, true, cellIndex);
        double[] yFit = lineFit(spot, val, has3d, n, 3, true, cellIndex);
        double[] zFit = lineFit(spot, val, has3d, n, 4, true, cellIndex);
        if (!Double.isNaN(xFit[0])) {
            fit.centerDistance = Math.sqrt(xFit[0] * xFit[0] + yFit[0] * yFit[0] + zFit[0] * zFit[0]);
        }

        // Remember slopes when we had enough tags to measure them
        if (!Double.isNaN(txFit[1]) && !Double.isNaN(xFit[1])) {
            lastSlopes[cellIndex][0] = txFit[1];
            lastSlopes[cellIndex][1] = tyFit[1];
            lastSlopes[cellIndex][2] = xFit[1];
            lastSlopes[cellIndex][3] = yFit[1];
            lastSlopes[cellIndex][4] = zFit[1];
            haveSlopes[cellIndex] = true;
        }
        return fit;
    }

    /**
     * Fits value = center + slope * spot through the visible tags.
     * Returns {center, slope}. slope is NaN when only one usable tag (center then uses the last slope).
     * center is NaN when no usable tags.
     */
    private double[] lineFit(double[] spot, double[][] val, boolean[] has3d, int n,
                             int which, boolean need3d, int cellIndex) {
        double sumS = 0, sumV = 0;
        int m = 0;
        for (int i = 0; i < n; i++) {
            if (need3d && !has3d[i]) continue;
            sumS += spot[i];
            sumV += val[i][which];
            m++;
        }
        if (m == 0) return new double[] {Double.NaN, Double.NaN};
        double meanS = sumS / m, meanV = sumV / m;

        double sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            if (need3d && !has3d[i]) continue;
            double ds = spot[i] - meanS;
            sxx += ds * ds;
            sxy += ds * (val[i][which] - meanV);
        }

        if (m >= 2 && sxx > 1e-9) {
            double slope = sxy / sxx;
            return new double[] {meanV - slope * meanS, slope};
        }
        // Only one tag: shift it to the center using the last measured slope, if we have one
        double slope = haveSlopes[cellIndex] ? lastSlopes[cellIndex][which] : 0;
        return new double[] {meanV - slope * meanS, Double.NaN};
    }
}