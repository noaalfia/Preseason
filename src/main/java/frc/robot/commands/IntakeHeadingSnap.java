package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeHeadingSnapConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.Drivebase.Swerve;

public class IntakeHeadingSnap extends Command {
    private final PS5Controller joystick;
    private final Swerve swerve;
    private Rotation2d targetHeading;
    private double rotationalVelocity;

    private final PIDController headingController;
    private final SwerveRequest.FieldCentric request = new SwerveRequest.FieldCentric();

    public IntakeHeadingSnap(Swerve swerve, PS5Controller joystick) {
        this.swerve = swerve;
        this.joystick = joystick;

        headingController = new PIDController(
                IntakeHeadingSnapConstants.HEADING_KP,
                IntakeHeadingSnapConstants.HEADING_KI,
                IntakeHeadingSnapConstants.HEADING_KD);
        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingController.setTolerance(IntakeHeadingSnapConstants.TOLERANCE_RAD);

        request.withDeadband(SwerveConstants.MAX_SPEED * 0.1)
               .withRotationalDeadband(0);

        addRequirements(swerve);
    }

    @Override
    public void initialize() {
        targetHeading = swerve.getState().Pose.getRotation();
        headingController.reset();
    }

    @Override
    public void execute() {
        double rawX = -joystick.getLeftY();
        double rawY = -joystick.getLeftX();

        if (Math.hypot(rawX, rawY) > 0.1) {
            Rotation2d driverHeading = Rotation2d.fromRadians(Math.atan2(rawY, rawX));
            
            boolean isRed = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
            targetHeading = isRed ? driverHeading.plus(Rotation2d.k180deg) : driverHeading;
        }

        Rotation2d currentHeading = swerve.getState().Pose.getRotation();
        double pidOutput = headingController.calculate(currentHeading.getRadians(), targetHeading.getRadians());

        if (headingController.atSetpoint()) {
            rotationalVelocity = 0;
        } else {
            rotationalVelocity = pidOutput + (IntakeHeadingSnapConstants.HEADING_KS * Math.signum(pidOutput));
        }

        rotationalVelocity = MathUtil.clamp(rotationalVelocity,
                -SwerveConstants.MAX_ANGULAR_RATE, SwerveConstants.MAX_ANGULAR_RATE);

        request.withVelocityX(rawX * SwerveConstants.MAX_SPEED)
               .withVelocityY(rawY * SwerveConstants.MAX_SPEED)
               .withRotationalRate(rotationalVelocity);
        swerve.setControl(request);
    }

    @Override
    public void end(boolean interrupted) {
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}