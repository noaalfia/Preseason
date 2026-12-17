package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulder;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulderIOSim;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulderIOTalonFX;

/**
 * LOOP OVERRUN TEST BRANCH: test/intake-shoulder
 * Only the IntakeShoulder (with its default command).
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createIntakeShoulder();
    }

    private IntakeShoulder intakeShoulder;
    private void createIntakeShoulder() {
        intakeShoulder = new IntakeShoulder(Robot.isReal() ? new IntakeShoulderIOTalonFX() : new IntakeShoulderIOSim());
        intakeShoulder.setDefaultCommand(intakeShoulder.setGatePosition(IntakeConstants.OPEN_POSITION));
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
