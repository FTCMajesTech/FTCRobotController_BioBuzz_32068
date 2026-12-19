package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/14: turns the robot to face our upward HIVE CELL using the Limelight.
// =====================================================================================

import com.pedropathing.follower.Follower;

/**
 * How it works:
 *   1. When the Limelight sees the CELL, it says how far left/right it is (tx, in degrees).
 *   2. We turn that into a TARGET HEADING: "the robot's heading right now, minus tx".
 *   3. The Pinpoint heading (fast and smooth) is used to turn to that heading.
 *      The camera only updates where the target is. So if the camera misses a few frames,
 *      the robot keeps turning to the last known target instead of jerking.
 *
 * Use: call update() every loop while aiming, then turnPower() for the turn input.
 * Call reset() when the driver lets go of the aim button.
 */
public class AutoAim {

    // ---- Tuning ----
    public static double AIM_TOLERANCE_DEG = 2.5;   // CHANGED 12/18: was 1.5 (robot stalled just outside it). "Aimed" within this
    public static double MIN_TURN_POWER = 0.10;     // CHANGED 12/19: was 0.08.     // NEW 12/18: TUNE. Smallest turn power used while outside the aim
    // window, so the robot can't stop just short (too little power to move)
    public static double TX_OFFSET_DEG = 0.0;       // trim: if shots always land left/right, adjust this
    // CHANGED 12/14: was Pedro's auto heading gain (4.38) and 0.6 max power, which was too fast.
    public static double kP = 2.0;                  // CHANGED 12/19: was 1.5. Turn power per radian of error (10 deg -> about 0.35 power)
    public static double MAX_TURN_POWER = 0.5;      // CHANGED 12/19: was 0.35. Cap so auto-aim never spins too hard
    public static double kD = 0.08;                 // CHANGED 12/19: was 0.05 (more damping for the faster turn). Raise if it overshoots
    // NEW 12/14: the camera's answer is always a little old. This makes up for the robot
    // having already turned a bit since the picture was taken (a cause of overshooting).
    public static double CAMERA_LATENCY_MS = 40;
    public static double MAX_STALENESS_MS = 100;    // ignore camera results older than this
    public static double LOST_TIMEOUT_MS = 500;     // keep using the last target this long after losing the tags

    private boolean haveTarget = false;
    private double targetHeading = 0;               // radians, same as follower.pose().heading()
    private long lastSeenMs = 0;

    /** Update the target heading from the camera. Call once per loop while aiming. */
    public void update(Follower follower, Vision vision) {
        long now = System.currentTimeMillis();
        double heading = follower.pose().heading();

        if (vision.hasTarget() && vision.getStalenessMs() <= MAX_STALENESS_MS) {
            // tx > 0 means the CELL is to the right. Turning right makes the heading smaller.
            double txRad = Math.toRadians(vision.getTargetTxDeg() + TX_OFFSET_DEG);
            // CHANGED 12/14: use where the robot was pointing when the picture was taken, not now
            double ageSec = (vision.getStalenessMs() + CAMERA_LATENCY_MS) / 1000.0;
            double headingAtPicture = heading - follower.velocity().omega * ageSec;
            targetHeading = wrap(headingAtPicture - txRad);
            haveTarget = true;
            lastSeenMs = now;
        } else if (haveTarget && now - lastSeenMs > LOST_TIMEOUT_MS) {
            haveTarget = false;   // lost the tags for too long: give turning back to the driver
        }
    }

    /** True if we know where to aim (saw the CELL recently). */
    public boolean hasTarget() { return haveTarget; }

    /** Turn power to use for the drive. Only meaningful when hasTarget() is true. */
    public double turnPower(Follower follower) {
        double error = getHeadingErrorRad(follower);
        double omega = follower.velocity().omega;   // how fast we're already turning (rad/s)
        // CHANGED 12/14: our own gentler gain instead of Pedro's auto heading gain
        double power = kP * error - kD * omega;
        // NEW 12/18: close to the target, kP * error gets too small to move the robot. Outside half
        // the aim window, always push at least MIN_TURN_POWER toward the target.
        if (Math.abs(Math.toDegrees(error)) > AIM_TOLERANCE_DEG * 0.5 && Math.abs(power) < MIN_TURN_POWER) {
            power = Math.copySign(MIN_TURN_POWER, error);
        }
        return Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, power));
    }

    /** True when we have a target and the robot is pointed within AIM_TOLERANCE_DEG of it. */
    public boolean isAimed(Follower follower) {
        return haveTarget && Math.abs(Math.toDegrees(getHeadingErrorRad(follower))) <= AIM_TOLERANCE_DEG;
    }

    /** How far the robot still has to turn, in radians. + means turn left (counterclockwise). */
    public double getHeadingErrorRad(Follower follower) {
        return wrap(targetHeading - follower.pose().heading());
    }

    public void reset() {
        haveTarget = false;
    }

    /** Keeps an angle between -180 and +180 degrees (in radians), so it always turns the short way. */
    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}