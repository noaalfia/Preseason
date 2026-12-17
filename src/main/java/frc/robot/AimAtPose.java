package frc.robot;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.lib.utils.AllianceFlip;
import frc.lib.utils.MotorUtils.Clamp;
import frc.robot.Constants.AimConstants;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.ShooterConstants;


public class AimAtPose {

    public static Translation2d getDistanceFromTarget(Pose2d robotPose) {
        Translation2d targetPose = AllianceFlip.apply(FieldConstants.Hub.innerCenterPoint.toTranslation2d());

        Logger.recordOutput("Auto Aim Command/Target Hub Position", targetPose);

        return targetPose.minus(robotPose.getTranslation());
    }
    
    public static double getPositionShoulderToTarget(Pose2d robotPose) {
        double distance = Clamp.clamp(
            getDistanceFromTarget(robotPose).getNorm(),
            AimConstants.MIN_SHOOTING_DISTANCE, 
            AimConstants.MAX_SHOOTING_DISTANCE
        );
        return HoodConstants.HOOD_ANGLE_MAP.get(distance);
    } 

    public static double getHoodAngleFromDistance(Pose2d robotPose) {
        return getPositionShoulderToTarget(robotPose);
    }

    public static double getHoodAngleFromDistance(double distance) {
        return HoodConstants.HOOD_ANGLE_MAP.get(distance);
    }

    public static double getVelocityShooterToTarget(Pose2d robotPose) {
        double distance = Clamp.clamp(
            getDistanceFromTarget(robotPose).getNorm(),
            AimConstants.MIN_SHOOTING_DISTANCE, 
            AimConstants.MAX_SHOOTING_DISTANCE
        );
        return ShooterConstants.SHOOTER_VELOCITY_MAP.get(distance);
    }

    public static double getDistanceFromTargetForFeed(Pose2d robotPose, Translation2d feedPose) {
        Translation2d targetPose = AllianceFlip.apply(feedPose);

        Logger.recordOutput("Auto Aim Command/Target feed position", targetPose);

        return targetPose.minus(robotPose.getTranslation()).getNorm();
    }

    private static Translation2d getClosestFeedPose(Pose2d robotPose) {
        return AimAtPose.getDistanceFromTargetForFeed(robotPose, AimConstants.LEFT_FEED_TARGET_POSE) > AimAtPose.getDistanceFromTargetForFeed(robotPose, AimConstants.RIGHT_FEED_TARGET_POSE) ? AimConstants.RIGHT_FEED_TARGET_POSE : AimConstants.LEFT_FEED_TARGET_POSE;
    }

    public static double getFeedDistance(Pose2d robotPose) {
        return AimAtPose.getDistanceFromTargetForFeed(robotPose, getClosestFeedPose(robotPose));
    }

    public static double getFeedAngle(Pose2d robotPose) {
        double distance = AimAtPose.getDistanceFromTargetForFeed(robotPose, getClosestFeedPose(robotPose));
        return HoodConstants.HOOD_ANGLE_MAP_FEED.get(distance);

    }

    public static Translation2d getFeedPose(Pose2d robotPose) {
        return getClosestFeedPose(robotPose);
    }
    
}
