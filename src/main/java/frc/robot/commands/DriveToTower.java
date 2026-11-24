package frc.robot.commands;

import java.io.IOException;
import org.json.simple.parser.ParseException;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.FieldConstants;
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulder;

public class DriveToTower {

    private static Command getPathCommand(String pathName) {
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);

            return AutoBuilder.pathfindThenFollowPath(
                path,
                SwerveConstants.DEFAULT_PATH_CONSTRAINTS
            );

        } catch (IOException | ParseException | FileVersionException exception) {
            DriverStation.reportError("Cannot import Tower path: " + exception.getMessage(), exception.getStackTrace());
        }
        return Commands.none();
    }

    public static Command goUnderTower(Swerve swerve, Intake intake, IntakeShoulder intakeShoulder) {
        // The paths are drawn on the blue side; AutoBuilder flips them for red.
        Command drive = Commands.either(
            getPathCommand("Under Left Tower"),
            getPathCommand("Under Right Tower"),
            () -> {
                boolean isRed = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
                double y = swerve.getState().Pose.getY();

                return isRed ? y < FieldConstants.Tower.oppCenterPoint.getY() : y > FieldConstants.Tower.centerPoint.getY();
            }
        );

        // same intake logic as the Superstructure: shoulder held open and the intake spinning while driving.
        // The intake stops through its default command (setSpinPercentageOutput(0)) when this ends.
        return new ParallelDeadlineGroup(
            drive,
            intakeShoulder.setGatePosition(IntakeConstants.OPEN_POSITION),
            intake.setSpinPercentageOutput(IntakeConstants.INTAKE_POWER)
        );
    }
}