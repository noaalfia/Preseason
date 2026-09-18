// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.List;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.subsystems.Drivebase.TunerConstantsA;
import frc.robot.subsystems.vision.limelight.LimelightIOGeneric;
import frc.robot.subsystems.vision.limelight.LimelightMT2;
import frc.robot.subsystems.vision.limelight.StdDevsCalculator;

public class RobotContainer {

  	private Swerve drivetrain;
  	PS5Controller joystick = new PS5Controller(0);

	// private SendableChooser<PathPlannerAuto> autoChooserPath;
	// private SendableChooser<Command> autoChooser;

  	public RobotContainer() {

    drivetrain = TunerConstantsA.createDrivetrain(
				List.of(
						new LimelightMT2(
								new LimelightIOGeneric(VisionConstants.LIMELIGHT_A_NAME),
								new StdDevsCalculator()::calculateSTDDevsMT2,
								() -> drivetrain.getState().Pose.getRotation()
						),
						new LimelightMT2(
							new LimelightIOGeneric(VisionConstants.LIMELIGHT_B_NAME),
							new StdDevsCalculator()::calculateSTDDevsMT2,
							() -> drivetrain.getState().Pose.getRotation()
						)
				)
		);

    configureBindings();
  }

  	private void configureBindings() {

	SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
				.withDeadband(SwerveConstants.MAX_SPEED * 0.15)
				.withRotationalDeadband(SwerveConstants.MAX_ANGULAR_RATE * 0.1) // Add a 10% deadband
				.withDriveRequestType(SwerveModule.DriveRequestType.Velocity);

		drivetrain.setDefaultCommand(
			drivetrain.applyRequest(() -> drive.withVelocityX(joystick.getLeftX() * SwerveConstants.MAX_SPEED * drivetrain.getSpeedMultiplier()) 
					.withVelocityY(joystick.getLeftY() * SwerveConstants.MAX_SPEED * drivetrain.getSpeedMultiplier())
					.withRotationalRate(joystick.getRightX() * SwerveConstants.MAX_ANGULAR_RATE * drivetrain.getSpeedMultiplier())
			)
		);
  	}

  // public Command getAutonomousCommand() {
  //   // An example command will be run in autonomous
  // }
}
