package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.RobotDrivetrain;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.vision.limelight.LimelightIOGeneric;
import frc.robot.subsystems.vision.limelight.LimelightMT2;
import frc.robot.subsystems.vision.limelight.StdDevsCalculator;
import java.util.List;

/**
 * LOOP OVERRUN TEST BRANCH: test/limelight-only
 * Only the limelights, WITHOUT swerve.
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createLimelightsOnly();
    }

    private List<LimelightMT2> limelights;

    private void createLimelightsOnly() {
        // Same limelights as the original code, WITHOUT swerve.
        // In the original code Swerve.periodic() polls them every loop; here a tiny subsystem does the same.
        // There is no gyro in this test, so the robot yaw is fixed at zero.
        if (SwerveConstants.CURRENT_DRIVETRAIN == RobotDrivetrain.DrivetrainA) {
            limelights = List.of(
                new LimelightMT2(new LimelightIOGeneric(VisionConstants.LIMELIGHT_A_NAME),
                    new StdDevsCalculator()::calculateSTDDevsMT2, () -> Rotation2d.kZero),
                new LimelightMT2(new LimelightIOGeneric(VisionConstants.LIMELIGHT_B_NAME),
                    new StdDevsCalculator()::calculateSTDDevsMT2, () -> Rotation2d.kZero)
            );
        } else {
            limelights = List.of(
                new LimelightMT2(new LimelightIOGeneric(VisionConstants.LIMELIGHT_B_NAME),
                    new StdDevsCalculator()::calculateSTDDevsMT2, () -> Rotation2d.kZero)
            );
        }

        new SubsystemBase() {
            @Override
            public void periodic() {
                limelights.forEach(limelight -> limelight.getPoseObservation());
            }
        };
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
