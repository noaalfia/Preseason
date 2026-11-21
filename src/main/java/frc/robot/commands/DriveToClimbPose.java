package frc.robot.commands;

import java.io.IOException;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.SwerveConstants;

public class DriveToClimbPose {

    public static Command pathFindAndFollow() {
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile("To ClimbPose");
        
            return AutoBuilder.pathfindThenFollowPath(
                path,
                SwerveConstants.DEFAULT_PATH_CONSTRAINTS
            );
        } catch (IOException | ParseException | FileVersionException exception) {
            DriverStation.reportError("Cannot import Climb to Pose path: " + exception.getMessage(), exception.getStackTrace());
        } 
        return Commands.none();
        
    }

}