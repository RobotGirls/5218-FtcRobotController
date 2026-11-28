package org.firstinspires.ftc.teamcode.purepursuit.ftc;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * Hands the robot's pose from an auto to the TeleOp that runs after it. Static fields survive
 * between OpModes until the robot restarts or new code is deployed.
 */
public final class PoseStorage {
    /** A saved pose older than this is from an earlier match or practice run and is ignored. */
    private static final long MAX_AGE_MS = 5 * 60 * 1000;

    private static Pose2d pose;
    private static long savedAtMs;

    private PoseStorage() {}

    public static synchronized void save(Pose2d robotPose) {
        pose = robotPose;
        savedAtMs = System.currentTimeMillis();
    }

    /**
     * Returns the saved pose once and forgets it, so a second TeleOp run (after the robot was
     * moved by hand) doesn't start from a stale spot. Null if there is nothing recent.
     */
    public static synchronized Pose2d take() {
        Pose2d saved = pose;
        pose = null;
        if (saved == null || System.currentTimeMillis() - savedAtMs > MAX_AGE_MS) {
            return null;
        }
        return saved;
    }
}
