package frc.robot.subsystems.SOTM;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import frc.lib.utils.AllianceFlip;
import frc.lib.utils.MotorUtils.Clamp;
import frc.robot.AimAtPose;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.SOTMConstants;

public class FeedCalculator {
    private static final FeedTrajectorySolver solver = new FeedTrajectorySolver();

    public static Translation2d getFeedTarget(Pose2d robotPose) {
        return AllianceFlip.apply(AimAtPose.getFeedPose(robotPose));
    }

    public static ShooterState calculate(Pose2d robotPose, ChassisSpeeds fieldVelocity) {
        Translation2d feedTarget = getFeedTarget(robotPose);

        Translation2d predicted = predictPosition(robotPose.getTranslation(), fieldVelocity);
        Translation2d shooterPos = applyShooterOffset(predicted, feedTarget);

        double distance = shooterPos.getDistance(feedTarget);
        Rotation2d angleToTarget = feedTarget.minus(shooterPos).getAngle();

        double hoodAngle = HoodConstants.HOOD_ANGLE_MAP_FEED.get(distance);
        double flywheelVel = solver.calculateVelocity(distance);

        ShooterState result = applyMotionCompensation(hoodAngle, flywheelVel, angleToTarget, fieldVelocity);

        return result;
    }

    private static Translation2d predictPosition(Translation2d position, ChassisSpeeds velocity) {
        if (!ShooterConfig.PREDICTION_ENABLED) {
            return position;
        }

        double dt = ShooterConfig.POSITION_LATENCY_SEC;
        return new Translation2d(
            position.getX() + velocity.vxMetersPerSecond * dt,
            position.getY() + velocity.vyMetersPerSecond * dt
        );
    }

    private static Translation2d applyShooterOffset(Translation2d position, Translation2d feedTarget) {
        Rotation2d angleToTarget = feedTarget.minus(position).getAngle();

        return position.plus(new Translation2d(SOTMConstants.SHOOTER_OFFSET_FORWARD, angleToTarget));
    }

    private static ShooterState applyMotionCompensation(double hoodAngleDeg, double flywheelVel,
                                                         Rotation2d angleToTarget, ChassisSpeeds robotVel) {
        if (!ShooterConfig.MOTION_COMP_ENABLED) {
            return new ShooterState(angleToTarget, hoodAngleDeg, flywheelVel);
        }

        double speed = Math.hypot(robotVel.vxMetersPerSecond, robotVel.vyMetersPerSecond);
        if (speed < 0.1) {
            return new ShooterState(angleToTarget, hoodAngleDeg, flywheelVel);
        }

        double hoodRad = Math.toRadians(hoodAngleDeg);
        double verticalVel = flywheelVel * Math.sin(hoodRad);
        double horizontalVel = flywheelVel * Math.cos(hoodRad);

        double idealVx = horizontalVel * angleToTarget.getCos();
        double idealVy = horizontalVel * angleToTarget.getSin();

        double shooterVx = idealVx - robotVel.vxMetersPerSecond;
        double shooterVy = idealVy - robotVel.vyMetersPerSecond;

        Rotation2d compensatedHeading = new Rotation2d(shooterVx, shooterVy);
        double shooterHorizontalVel = Math.hypot(shooterVx, shooterVy);
        double compensatedHoodAngle = Math.toDegrees(Math.atan2(verticalVel, shooterHorizontalVel));
        double compensatedFlywheelVel = Math.hypot(shooterHorizontalVel, verticalVel);

        compensatedHoodAngle = Clamp.clamp(compensatedHoodAngle, SOTMConstants.MIN_HOOD_ANGLE, SOTMConstants.MAX_HOOD_ANGLE);
        compensatedFlywheelVel = Clamp.clamp(compensatedFlywheelVel, SOTMConstants.MIN_FLYWHEEL_VEL, SOTMConstants.MAX_FLYWHEEL_VEL);

        return new ShooterState(compensatedHeading, compensatedHoodAngle, compensatedFlywheelVel);
    }
}
