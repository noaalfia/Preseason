package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.JoystickConstants;
import frc.robot.Constants.JoystickConstants.JoystickButtons;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.RobotDrivetrain;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.subsystems.Drivebase.TunerConstantsA;
import frc.robot.subsystems.Drivebase.TunerConstantsB;
import frc.robot.subsystems.vision.limelight.LimelightIOGeneric;
import frc.robot.subsystems.vision.limelight.LimelightMT2;
import frc.robot.subsystems.vision.limelight.StdDevsCalculator;
import java.util.List;

/**
 * LOOP OVERRUN TEST BRANCH: test/swerve-with-limelight
 * Swerve WITH the limelights, exactly like the original code.
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {
    private final PS5Controller joystick = new PS5Controller(JoystickConstants.JOYSTICK_PORT);

    public RobotContainer() {
        createSwerveWithVision();
    }

    private Swerve drivetrain;

    private void createSwerveWithVision() {
        // Exactly like the original code
        if (SwerveConstants.CURRENT_DRIVETRAIN == RobotDrivetrain.DrivetrainA) {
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
        } else {
            drivetrain = TunerConstantsB.createDrivetrain(
                List.of(
                    new LimelightMT2(
                        new LimelightIOGeneric(VisionConstants.LIMELIGHT_B_NAME),
                        new StdDevsCalculator()::calculateSTDDevsMT2,
                        () -> drivetrain.getPigeon2().getRotation2d()
                    )
                )
            );
        }
        bindDrive();
    }

    private void bindDrive() {
        // Same driving as the original code
        SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
                .withDeadband(SwerveConstants.MAX_SPEED * 0.1)
                .withRotationalDeadband(SwerveConstants.MAX_SPEED * 0.1)
                .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() -> drive.withVelocityX(joystick.getLeftY() * SwerveConstants.MAX_SPEED * -1)
                    .withVelocityY(joystick.getLeftX() * SwerveConstants.MAX_SPEED * -1)
                    .withRotationalRate(joystick.getRightX() * SwerveConstants.MAX_ANGULAR_RATE * -1)
            )
        );
        new JoystickButton(joystick, JoystickButtons.Option.buttonIndex).onTrue(drivetrain.runOnce(() -> drivetrain.resetRotation()));
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
