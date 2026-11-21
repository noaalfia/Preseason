package frc.robot.subsystems.SOTM;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import frc.lib.utils.AllianceFlip;
import frc.lib.utils.MotorUtils.Clamp;
import frc.robot.AimAtPose;
import frc.robot.FieldConstants;
import frc.robot.Constants.SOTMConstants;

/**
 * Shooter On The Move (SOTM) Calculator.
 * Calculates hood angle, flywheel velocity, and heading compensation for shooting while moving.
 */
public class SOTMCalculator {
    private static final TrajectorySolver solver = new TrajectorySolver();

    public static Translation2d getTARGET() {
        return AllianceFlip.apply(new Translation2d(FieldConstants.Hub.topCenterPoint.getX(), FieldConstants.Hub.topCenterPoint.getY()));
    }

    public static ShooterState calculate(Pose2d robotPose, ChassisSpeeds fieldVelocity) {
        Translation2d predicted = predictPosition(robotPose.getTranslation(), fieldVelocity);
        Translation2d shooterPos = applyShooterOffset(predicted);

        double distance = shooterPos.getDistance(getTARGET());
        Rotation2d angleToTarget = getTARGET().minus(shooterPos).getAngle();

        double hoodAngle = AimAtPose.getHoodAngleFromDistance(distance);
        double flywheelVel = ShooterConfig.AUTO_FLYWHEEL_ENABLED
            ? solver.calculateVelocity(distance)
            : ShooterConfig.MANUAL_FLYWHEEL_VEL;

        ShooterState result = applyMotionCompensation(hoodAngle, flywheelVel, angleToTarget, fieldVelocity);

        Translation2d virtualTarget = shooterPos.plus(new Translation2d(distance, result.targetHeading));
        Logger.recordOutput("SOTM/Target Angle With Compinsation", result.targetHeading);
        Logger.recordOutput("SOTM/VirtualTarget", new Pose2d(virtualTarget, result.targetHeading));
        Logger.recordOutput("SOTM/ActualTarget", new Pose2d(getTARGET(), angleToTarget));

        return result;
    }

    public static Supplier<ShooterState> calculate(Supplier<Pose2d> robotPose, Supplier<ChassisSpeeds> fieldVelocity) {
        return () -> calculate(robotPose.get(), fieldVelocity.get());
    }

    public static Supplier<Translation2d> getVirtualTarget(Supplier<Pose2d> robotPose, Supplier<ChassisSpeeds> fieldVelocity) {
        return () -> {
            ShooterState state = calculate(robotPose.get(), fieldVelocity.get());
            Translation2d predicted = predictPosition(robotPose.get().getTranslation(), fieldVelocity.get());
            Translation2d shooterPos = applyShooterOffset(predicted);
            double distance = shooterPos.getDistance(getTARGET());
            return shooterPos.plus(new Translation2d(distance, state.targetHeading));
        };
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

    private static Translation2d applyShooterOffset(Translation2d position) {
        Rotation2d angleToTarget = getTARGET().minus(position).getAngle();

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

        Logger.recordOutput("SOTM/Comp/RobotVelX", robotVel.vxMetersPerSecond);
        Logger.recordOutput("SOTM/Comp/RobotVelY", robotVel.vyMetersPerSecond);
        Logger.recordOutput("SOTM/Comp/AngleToTargetDeg", angleToTarget.getDegrees());
        Logger.recordOutput("SOTM/Comp/IdealVx", idealVx);
        Logger.recordOutput("SOTM/Comp/IdealVy", idealVy);
        Logger.recordOutput("SOTM/Comp/ShooterVx", shooterVx);
        Logger.recordOutput("SOTM/Comp/ShooterVy", shooterVy);
        Logger.recordOutput("SOTM/Comp/CompensatedHeadingDeg", compensatedHeading.getDegrees());
        Logger.recordOutput("SOTM/Comp/HeadingDeltaDeg", compensatedHeading.minus(angleToTarget).getDegrees());

        return new ShooterState(compensatedHeading, compensatedHoodAngle, compensatedFlywheelVel);
    }

    public static double getDistanceToTarget(Pose2d pose) {
        return pose.getTranslation().getDistance(getTARGET());

    }

    public static Rotation2d getAngleToTarget(Pose2d pose) {
        return getTARGET().minus(pose.getTranslation()).getAngle();

    }

}
