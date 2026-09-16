// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.List;

import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.subsystems.Drivebase.TunerConstantsA;
import frc.robot.subsystems.vision.limelight.LimelightIOGeneric;
import frc.robot.subsystems.vision.limelight.LimelightMT2;
import frc.robot.subsystems.vision.limelight.StdDevsCalculator;

public class RobotContainer {

  private Swerve drivetrain;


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
    
  }

  // public Command getAutonomousCommand() {
  //   // An example command will be run in autonomous
  // }
}
