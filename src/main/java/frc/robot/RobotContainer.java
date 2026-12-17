package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Intake.IntakeIOSim;
import frc.robot.subsystems.Intake.IntakeIOTalonFX;

/**
 * LOOP OVERRUN TEST BRANCH: test/intake
 * Only the Intake (with its default command).
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createIntake();
    }

    private Intake intake;
    private void createIntake() {
        intake = new Intake(Robot.isReal() ? new IntakeIOTalonFX() : new IntakeIOSim());
        intake.setDefaultCommand(intake.setSpinPercentageOutput(0));
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
