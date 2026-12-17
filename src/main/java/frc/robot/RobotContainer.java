package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IndexerConstants;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.Indexer.IndexerIOSim;
import frc.robot.subsystems.Indexer.IndexerIOTalonFX;

/**
 * LOOP OVERRUN TEST BRANCH: test/indexer
 * Only the Indexer (with its default command).
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createIndexer();
    }

    private Indexer indexer;
    private void createIndexer() {
        indexer = new Indexer(Robot.isReal() ? new IndexerIOTalonFX() : new IndexerIOSim());
        indexer.setDefaultCommand(indexer.setAllIndexer(IndexerConstants.DORITO_REST_POWER, IndexerConstants.SHOOTER_REST_POWER, IndexerConstants.SPIN_REST_POWER));
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
