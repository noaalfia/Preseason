// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.PoseToPointConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.SOTM.SOTMCalculator;
import frc.robot.subsystems.SOTM.ShooterState;
import frc.robot.subsystems.Drivebase.Swerve;

public class PoseToPointPIDF extends Command {
    private final Supplier<Translation2d> targetPose;
    private final PS5Controller joystick;
    private boolean isUsingMotionComp = false;
    private boolean isAtSetPoint = false;
    private boolean isAuto = false;
    private final Swerve swerve;
    private Rotation2d targetHeading;
    private Supplier<ShooterState> shooterState;
    double rotationalVelocity;

    private final PIDController headingController;
    private final SwerveRequest.FieldCentric request = new SwerveRequest.FieldCentric();

    public PoseToPointPIDF(Swerve swerve, PS5Controller joystick, Supplier<Translation2d> targetPose) {
        this.swerve = swerve;
        this.joystick = joystick;
        this.targetPose = targetPose;
        isUsingMotionComp = false;

        headingController = new PIDController(
                PoseToPointConstants.HEADING_KP,
                PoseToPointConstants.HEADING_KI,
                PoseToPointConstants.HEADING_KD);
        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(PoseToPointConstants.TOLERANCE_RAD);

        request.withDeadband(SwerveConstants.MAX_SPEED * 0.1)
                .withRotationalDeadband(0);

        addRequirements(swerve);
    }

    public PoseToPointPIDF(Swerve swerve, PS5Controller joystick, Supplier<ShooterState> shooterState, boolean useMotionComp, boolean isAuto) {
        this.swerve = swerve;
        this.joystick = joystick;
        this.targetPose = () -> SOTMCalculator.getTARGET();
        isUsingMotionComp = useMotionComp;
        this.shooterState = shooterState;
        this.isAuto = isAuto;
        headingController = new PIDController(
                PoseToPointConstants.HEADING_KP,
                PoseToPointConstants.HEADING_KI,
                PoseToPointConstants.HEADING_KD);
        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(PoseToPointConstants.TOLERANCE_RAD);

        request.withDeadband(SwerveConstants.MAX_SPEED * 0.1)
                .withRotationalDeadband(0);

        if (!isAuto) {
            addRequirements(swerve);
            
        }
    }

    @Override
    public void initialize() {
        headingController.reset();
        if (isAuto) {
            PPHolonomicDriveController.overrideRotationFeedback(() -> rotationalVelocity);
        }
    }

    @Override
    public void execute() {
        if (isUsingMotionComp) {
            targetHeading = shooterState.get().targetHeading;
        } else {
            targetHeading = Rotation2d.fromRadians(
            Math.atan2(
                targetPose.get().getY() - swerve.getState().Pose.getY(),
                targetPose.get().getX() - swerve.getState().Pose.getX()
            )).plus(Rotation2d.fromDegrees(0));
        }

        if (Math.abs(swerve.getState().Speeds.vyMetersPerSecond) > 0.3) {
            headingController.setP(5);
            headingController.setI(0);
            headingController.setD(0);
        } else {
            headingController.setP(PoseToPointConstants.HEADING_KP);
            headingController.setI(PoseToPointConstants.HEADING_KI);
            headingController.setD(PoseToPointConstants.HEADING_KD);
        }
        
        double currentHeading = swerve.getState().Pose.getRotation().getRadians();
        double pidOutput = headingController.calculate(currentHeading, targetHeading.getRadians());

        if (headingController.atSetpoint()) {
            rotationalVelocity = 0;
        } else {
            rotationalVelocity = pidOutput + (PoseToPointConstants.HEADING_KS * Math.signum(pidOutput));
        }

        rotationalVelocity = MathUtil.clamp(rotationalVelocity,
                -SwerveConstants.MAX_ANGULAR_RATE, SwerveConstants.MAX_ANGULAR_RATE);
        
        if (!isAuto) {
            request.withVelocityX(-joystick.getLeftY() * SwerveConstants.MAX_SPEED * 0.5)
                .withVelocityY(-joystick.getLeftX() * SwerveConstants.MAX_SPEED * 0.5)
                .withRotationalRate(rotationalVelocity);
            swerve.setControl(request);
        }
        isAtSetPoint = headingController.atSetpoint();

        Logger.recordOutput("PoseToPointPIDF/Angle Error", targetHeading.minus(swerve.getState().Pose.getRotation()).getDegrees());
        Logger.recordOutput("PoseToPointPIDF/TargetHeading", targetHeading.getDegrees());
        Logger.recordOutput("PoseToPointPIDF/Target Translation", targetPose.get());
        Logger.recordOutput("PoseToPointPIDF/Rotational Velocity", rotationalVelocity);
        Logger.recordOutput("PoseToPointPIDF/PID Output", pidOutput);
    }

    @Override
    public void end(boolean interrupted) {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
