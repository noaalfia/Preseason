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
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.subsystems.Drivebase.TunerConstantsA;
import frc.robot.subsystems.Drivebase.TunerConstantsB;
import frc.robot.subsystems.SOTM.SOTM;
import java.util.List;

/**
 * LOOP OVERRUN TEST BRANCH: test/swerve-sotm
 * Swerve (without limelights) + SOTM.
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {
    private final PS5Controller joystick = new PS5Controller(JoystickConstants.JOYSTICK_PORT);

    public RobotContainer() {
        createSwerveNoVision();
        createSOTM();
    }

    private Swerve drivetrain;

    private void createSwerveNoVision() {
        // Same drivetrain as the original code, but with an EMPTY limelight list
        if (SwerveConstants.CURRENT_DRIVETRAIN == RobotDrivetrain.DrivetrainA) {
            drivetrain = TunerConstantsA.createDrivetrain(List.of());
        } else {
            drivetrain = TunerConstantsB.createDrivetrain(List.of());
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

    private SOTM sotm;
    private void createSOTM() {
        sotm = new SOTM(drivetrain);
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
