package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/14: hands the robot's position and alliance from autonomous to TeleOp.
// =====================================================================================

import com.pedropathing.math.Pose;

/**
 * "static" variables stay in memory between OpModes (until the Robot Controller app restarts).
 * Auto saves the robot's pose here every loop, and TeleOp picks it up at INIT.
 * That way TeleOp knows which way the robot is really facing, so field-centric
 * driving is correct right away with no button press.
 *
 * TeleOp uses the saved pose only once, so an old pose from an earlier run isn't reused.
 */
public class PoseStorage {
    private static Pose pose = null;
    private static Vision.Alliance alliance = Vision.Alliance.RED;

    /** Call every loop in auto, after follower.update(). */
    public static void save(Pose currentPose, Vision.Alliance currentAlliance) {
        pose = currentPose;
        alliance = currentAlliance;
    }

    /** True if an auto saved a pose that TeleOp hasn't used yet. */
    public static boolean hasPose() {
        return pose != null;
    }

    public static Pose getPose() { return pose; }

    public static Vision.Alliance getAlliance() { return alliance; }

    /** TeleOp calls this after reading the pose, so it isn't reused next time. */
    public static void clear() {
        pose = null;
    }
}