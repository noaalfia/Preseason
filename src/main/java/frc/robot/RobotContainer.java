package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Hood.HoodIOSim;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.Indexer.IndexerIOSim;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Intake.IntakeIOSim;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulder;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulderIOSim;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.Shooter.ShooterIOSim;

/**
 * LOOP OVERRUN TEST BRANCH: test/all-sims
 * SIMULATION of all 5 mechanisms (IOSim classes, even on the real robot). No real motors, no swerve, no limelight.
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createIndexer();
        createShooter();
        createIntake();
        createIntakeShoulder();
        createHood();
    }

    private Indexer indexer;
    private void createIndexer() {
        // SIMULATION ONLY: always the IOSim class, also on the real robot
        indexer = new Indexer(new IndexerIOSim());
        indexer.setDefaultCommand(indexer.setAllIndexer(IndexerConstants.DORITO_REST_POWER, IndexerConstants.SHOOTER_REST_POWER, IndexerConstants.SPIN_REST_POWER));
    }

    private Shooter shooter;
    private void createShooter() {
        // SIMULATION ONLY: always the IOSim class, also on the real robot
        shooter = new Shooter(new ShooterIOSim());
        shooter.setDefaultCommand(shooter.setBothVelocity(0));
    }

    private Intake intake;
    private void createIntake() {
        // SIMULATION ONLY: always the IOSim class, also on the real robot
        intake = new Intake(new IntakeIOSim());
        intake.setDefaultCommand(intake.setSpinPercentageOutput(0));
    }

    private IntakeShoulder intakeShoulder;
    private void createIntakeShoulder() {
        // SIMULATION ONLY: always the IOSim class, also on the real robot
        intakeShoulder = new IntakeShoulder(new IntakeShoulderIOSim());
        intakeShoulder.setDefaultCommand(intakeShoulder.setGatePosition(IntakeConstants.OPEN_POSITION));
    }

    private Hood hood;
    private void createHood() {
        // SIMULATION ONLY: always the IOSim class, also on the real robot
        hood = new Hood(new HoodIOSim());
        hood.setDefaultCommand(hood.setBothAngle(HoodConstants.MIN_ANGLE));
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
