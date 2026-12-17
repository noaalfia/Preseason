package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.Drivebase.Swerve;

import java.util.function.Supplier;

public class RunToPose extends SequentialCommandGroup {
    private final Supplier<Pose2d> targetSupplier;
    private final Swerve drivetrain;

    public RunToPose(Swerve drivetrain, Supplier<Pose2d> targetSupplier) {
        this.drivetrain = drivetrain;
        this.targetSupplier = targetSupplier;

        addCommands(
            DriveToClimbPose.pathFindAndFollow(),
            new HybridRunToPose(drivetrain, targetSupplier)
        );

    }
  
}