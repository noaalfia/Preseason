package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.HoodConstants;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Hood.HoodIOSim;
import frc.robot.subsystems.Hood.HoodIOTalonFX;

/**
 * LOOP OVERRUN TEST BRANCH: test/hood
 * Only the Hood (with its default command).
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createHood();
    }

    private Hood hood;
    private void createHood() {
        hood = new Hood(Robot.isReal() ? new HoodIOTalonFX() : new HoodIOSim());
        hood.setDefaultCommand(hood.setBothAngle(HoodConstants.MIN_ANGLE));
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
