package frc.lib.utils;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.FieldConstants;

/**
 * Utility functions for validating vision pose measurements
 * before applying them to the pose estimator.
 */
public class VisionValidation {
    private static final double FIELD_MARGIN = 0.5;

    /**
     * Returns true if the pose is outside the field boundaries (with margin).
     * Rejects clearly invalid vision measurements that place the robot off-field.
     */
    public static boolean isPoseOutsideField(Pose2d pose) {
        return pose.getX() < -FIELD_MARGIN
            || pose.getX() > FieldConstants.fieldLength + FIELD_MARGIN
            || pose.getY() < -FIELD_MARGIN
            || pose.getY() > FieldConstants.fieldWidth + FIELD_MARGIN;
    }

    /**
     * Returns true if the distance between the current pose and the vision pose
     * exceeds the given threshold. This can be used to reject large pose jumps,
     * but may also prevent recovery from large estimation errors — use with caution.
     */
    public static boolean isPoseJumpTooLarge(Pose2d currentPose, Pose2d visionPose, double maxJumpMeters) {
        double jump = currentPose.getTranslation().getDistance(visionPose.getTranslation());
        return jump > maxJumpMeters;
    }

    /**
     * Returns true if the gyro angular velocity exceeds the given threshold (in deg/s).
     * Vision measurements during fast rotation are unreliable due to motion blur.
     */
    public static boolean isGyroRateTooHigh(double gyroRateDegPerSec, double maxRateDegPerSec) {
        return Math.abs(gyroRateDegPerSec) > maxRateDegPerSec;
    }
}
