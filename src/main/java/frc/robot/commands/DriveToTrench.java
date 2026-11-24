package frc.robot.commands;

import java.util.List;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.utils.AllianceFlip;
import frc.lib.utils.MotorUtils.Clamp;
import frc.robot.Constants.SwerveConstants;
import frc.robot.FieldConstants;
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.Constants.DToTConstants;;

public class DriveToTrench extends Command {

    public static Translation2d findClosestTrench(Swerve swerve) {
        // double y = swerve.getState().Pose.getY();
        double x = swerve.getState().Pose.getX();

        // boolean isLeft = y > DToTConstants.HALF_Y_AXIS;
        // boolean isNeutral = (x > 4.07) && (x < 12.47);
        boolean isRedField = x > 8.27;

        Translation2d targetPoint = isRedField ? swerve.getState().Pose.getTranslation().nearest(DToTConstants.targetPointRed)
                                                : swerve.getState().Pose.getTranslation().nearest(DToTConstants.targetPointblue);

        Logger.recordOutput("DriveToTrench/findClosestTrench/targetPoint", targetPoint);
        Logger.recordOutput("DriveToTrench/findClosestTrench/isR", isRedField);

        return targetPoint;

    }

    private static Pose2d getTargetPose(Swerve swerve) {
        double y = swerve.getState().Pose.getY();
        double x = swerve.getState().Pose.getX();

        boolean isLeft = y > DToTConstants.HALF_Y_AXIS;
        boolean isNeutral = (x > 4.07) && (x < 12.47);
        
        Rotation2d currentAngle = swerve.getState().Pose.getRotation();
        Translation2d targetPoint = findClosestTrench(swerve);
        Rotation2d allianceAngle = Math.cos(currentAngle.getRadians()) > 0 ? 
                Rotation2d.fromDegrees(0) : Rotation2d.fromDegrees(180);

        Rotation2d neutralAngle = isLeft ? Rotation2d.fromDegrees(270) : Rotation2d.fromDegrees(90);

        Rotation2d targetAngle = isNeutral ? neutralAngle : allianceAngle;
        Pose2d targetpose = new Pose2d(targetPoint.getX(), targetPoint.getY(), targetAngle);

        Logger.recordOutput("DriveToTrench/getTargetPose/CurrentAngle", currentAngle);
        Logger.recordOutput("DriveToTrench/getTargetPose/TargetPoint", targetPoint);
        Logger.recordOutput("DriveToTrench/getTargetPose/TargetAngle", targetAngle);
        Logger.recordOutput("DriveToTrench/getTargetPose/TargetPose", targetpose);
        Logger.recordOutput("DriveToTrench/getTargetPose/isN", isNeutral);
        Logger.recordOutput("DriveToTrench/getTargetPose/isL", isLeft);

        return targetpose;
    }
        
    public static Command goUnderTrench(Swerve swerve, DoubleSupplier joystickXSupplier, DoubleSupplier joystickYSupplier){
        return Commands.defer(() -> {
            Pose2d targetPose = getTargetPose(swerve);

            PIDController xPIDController = new PIDController(DToTConstants.X_CONTROLLER_KP, DToTConstants.X_CONTROLLER_KI, DToTConstants.X_CONTROLLER_KD);
            PIDController yPIDController = new PIDController(DToTConstants.Y_CONTROLLER_KP, DToTConstants.Y_CONTROLLER_KI, DToTConstants.Y_CONTROLLER_KD);
            PIDController thetaPIDController = new PIDController(DToTConstants.THETA_KP, DToTConstants.THETA_KI, DToTConstants.THETA_KD);

            xPIDController.setTolerance(DToTConstants.X_ERROR_TOLERANCE);
            yPIDController.setTolerance(DToTConstants.Y_ERROR_TOLERANCE);
            thetaPIDController.setTolerance(DToTConstants.THETA_ERROR_TOLERANCE);

            xPIDController.setSetpoint(targetPose.getX());
            yPIDController.setSetpoint(targetPose.getY());
            thetaPIDController.setSetpoint(targetPose.getRotation().getDegrees());
            thetaPIDController.enableContinuousInput(-180, 180);

            SwerveRequest.FieldCentric pidRequest = new SwerveRequest.FieldCentric();
            double max = DToTConstants.MAX_POWER;
            // arrive at the target with the drive-through speed so there is no stop between the two stages
            double min = Math.hypot(DToTConstants.X_VELOCITY, DToTConstants.Y_VELOCITY) / SwerveConstants.MAX_SPEED;

            Command pathfindToStart = Commands.run(() -> {
                Pose2d currentPose = swerve.getState().Pose;

                double xPower = xPIDController.calculate(currentPose.getX());
                double yPower = yPIDController.calculate(currentPose.getY());

                double power = Math.hypot(xPower, yPower);
                if (power > 0) {
                    double scale = Clamp.clamp(power, min, max) / power;
                    xPower *= scale;
                    yPower *= scale;
                }

                double thetaPower = Math.toRadians(thetaPIDController.calculate(currentPose.getRotation().getDegrees()));
                thetaPower = Clamp.clamp(thetaPower, -max, max);

                double flip = AllianceFlip.shouldFlip() ? -1 : 1;
                double velocityX = flip * xPower * SwerveConstants.MAX_SPEED;
                double velocityY = flip * yPower * SwerveConstants.MAX_SPEED;

                double joystickX = -joystickYSupplier.getAsDouble();
                double joystickY = -joystickXSupplier.getAsDouble();
                boolean isDriverOverride = Math.hypot(joystickX, joystickY) > DToTConstants.JOYSTICK_DEADBAND;

                if (isDriverOverride) {
                    velocityX = joystickX * SwerveConstants.MAX_SPEED * swerve.getSpeedMultiplier();
                    velocityY = joystickY * SwerveConstants.MAX_SPEED * swerve.getSpeedMultiplier();
                }

                swerve.setControl(
                    pidRequest
                        .withVelocityX(velocityX)
                        .withVelocityY(velocityY)
                        .withRotationalRate(thetaPower * SwerveConstants.MAX_ANGULAR_RATE)
                );

                Logger.recordOutput("DriveToTrench/goUnderTrench/RunToPose/X-Power", xPower);
                Logger.recordOutput("DriveToTrench/goUnderTrench/RunToPose/Y-Power", yPower);
                Logger.recordOutput("DriveToTrench/goUnderTrench/RunToPose/Theta-Power", thetaPower);
                Logger.recordOutput("DriveToTrench/goUnderTrench/RunToPose/X-Error", xPIDController.getError());
                Logger.recordOutput("DriveToTrench/goUnderTrench/RunToPose/Y-Error", yPIDController.getError());
                Logger.recordOutput("DriveToTrench/goUnderTrench/RunToPose/ThetaError", thetaPIDController.getError());
                Logger.recordOutput("DriveToTrench/goUnderTrench/RunToPose/isDriverOverride", isDriverOverride);
            }, swerve).until(() -> xPIDController.atSetpoint() && yPIDController.atSetpoint() && thetaPIDController.atSetpoint());

            SwerveRequest.FieldCentricFacingAngle request = new SwerveRequest.FieldCentricFacingAngle();

            double x = swerve.getState().Pose.getX();
            boolean isLtoR = (x < 4.07) ||((x < 12.47) && (x > 8.27));
            boolean isRed = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
            double direction = isLtoR ? 1 : -1;
            double directionFR = isRed ? -direction : direction;

            Command driveThrough = Commands.run(() -> {

                swerve.setControl(
                    request
                        .withTargetDirection(targetPose.getRotation())
                        .withVelocityX(DToTConstants.X_VELOCITY * directionFR)
                        .withVelocityY(DToTConstants.Y_VELOCITY)
                );

                Logger.recordOutput("DriveToTrench/goUnderTrench/DriveThrough/TargetDirection", targetPose.getRotation());
            }, swerve).withTimeout(DToTConstants.TIME_OUT);

            return pathfindToStart.andThen(driveThrough);
        }, Set.of(swerve));
    }
}

