package frc.robot.subsystems.SOTM;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import frc.robot.Constants.SOTMConstants;
import frc.robot.commands.PoseToPointPIDF;
import frc.robot.subsystems.Drivebase.Swerve;

/**
 * Shooter On The Move subsystem.
 * Continuously calculates shooting parameters and provides swerve aiming control.
 */
public class SOTM extends SubsystemBase {

    private final Swerve swerve;

    private ShooterState state = new ShooterState(new Rotation2d(), 45.0, 0.0);

    public SOTM(Swerve swerve) {
        this.swerve = swerve;
    }

    @Override
    public void periodic() {
        Pose2d pose = swerve.getState().Pose;
        ChassisSpeeds robotSpeeds = swerve.getState().Speeds;
        ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(robotSpeeds, pose.getRotation());

        state = SOTMCalculator.calculate(pose, fieldSpeeds);

        log(pose, robotSpeeds);
    }


    public double getHoodAngle() {
        return state.hoodAngleDeg;
    }

    public double getFlywheelVelocityMs() {
        return state.flywheelVelMs;
    }

    public double getFlywheelVelocityRps() {
        return toMotorRps(state.flywheelVelMs);
    }

    public Rotation2d getTargetHeading() {
        return state.targetHeading;
    }

    public double getDistanceToTarget() {
        return swerve.getState().Pose.getTranslation().getDistance(SOTMCalculator.getTARGET());
    }

    public Rotation2d getAngleToTarget() {
        return SOTMCalculator.getTARGET().minus(swerve.getState().Pose.getTranslation()).getAngle();
    }

    public Supplier<Command> aimCommand(PS5Controller joystick, boolean isAuto) {
        return () -> new PoseToPointPIDF(swerve, joystick, () -> SOTMCalculator.calculate(
            swerve.getState().Pose,
            ChassisSpeeds.fromRobotRelativeSpeeds(swerve.getState().Speeds, swerve.getState().Pose.getRotation())
        ), true, isAuto);
    }


    private double toMotorRps(double exitVelocityMs) {
        return (exitVelocityMs / (2 * Math.PI * SOTMConstants.FLYWHEEL_RADIUS)) * SOTMConstants.FLYWHEEL_GEAR_RATIO * SOTMConstants.POWER_CONSTANT;
    }

    public double getHeadingErrorDeg() {
        return state.targetHeading.minus(swerve.getState().Pose.getRotation()).getDegrees();
    }

    public boolean isHeadingOnTarget() {
        return Math.abs(getHeadingErrorDeg()) < 1.0;
    }

    private void log(Pose2d pose, ChassisSpeeds speeds) {
        Logger.recordOutput("SOTM/HoodAngleDeg", state.hoodAngleDeg);
        Logger.recordOutput("SOTM/FlywheelVelMs", state.flywheelVelMs);
        Logger.recordOutput("SOTM/FlywheelRps", toMotorRps(state.flywheelVelMs));
        Logger.recordOutput("SOTM/TargetHeadingDeg", state.targetHeading.getDegrees());
        Logger.recordOutput("SOTM/DistanceToTarget", getDistanceToTarget());

        double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);

        if (speed < 0.1) {
            Logger.recordOutput("SOTM/TrajectoryWithComp", new Pose3d[0]);
            Logger.recordOutput("SOTM/TrajectoryWithoutComp", new Pose3d[0]);
            return;
        }

        ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, pose.getRotation());

        Logger.recordOutput("SOTM/TrajectoryWithComp", TrajectoryPredictor.withMotionComp(pose, fieldSpeeds, state));
        Logger.recordOutput("SOTM/TrajectoryWithoutComp", TrajectoryPredictor.withoutMotionComp(pose, fieldSpeeds));
    }
}
