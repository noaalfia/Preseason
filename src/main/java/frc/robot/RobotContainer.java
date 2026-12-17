package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.Shooter.ShooterIOSim;
import frc.robot.subsystems.Shooter.ShooterIOTalonFX;

/**
 * LOOP OVERRUN TEST BRANCH: test/shooter
 * Only the Shooter (with its default command).
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createShooter();
    }

    private Shooter shooter;
    private void createShooter() {
        shooter = new Shooter(Robot.isReal() ? new ShooterIOTalonFX() : new ShooterIOSim());
        shooter.setDefaultCommand(shooter.setBothVelocity(0));
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
