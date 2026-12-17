package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Hood.HoodIOSim;
import frc.robot.subsystems.Hood.HoodIOTalonFX;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.Indexer.IndexerIOSim;
import frc.robot.subsystems.Indexer.IndexerIOTalonFX;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Intake.IntakeIOSim;
import frc.robot.subsystems.Intake.IntakeIOTalonFX;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulder;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulderIOSim;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulderIOTalonFX;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.Shooter.ShooterIOSim;
import frc.robot.subsystems.Shooter.ShooterIOTalonFX;

/**
 * LOOP OVERRUN TEST BRANCH: test/all-mechanisms
 * Shooter + Hood + Indexer + Intake + IntakeShoulder together (real motors). No swerve, no limelight.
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
        indexer = new Indexer(Robot.isReal() ? new IndexerIOTalonFX() : new IndexerIOSim());
        indexer.setDefaultCommand(indexer.setAllIndexer(IndexerConstants.DORITO_REST_POWER, IndexerConstants.SHOOTER_REST_POWER, IndexerConstants.SPIN_REST_POWER));
    }

    private Shooter shooter;
    private void createShooter() {
        shooter = new Shooter(Robot.isReal() ? new ShooterIOTalonFX() : new ShooterIOSim());
        shooter.setDefaultCommand(shooter.setBothVelocity(0));
    }

    private Intake intake;
    private void createIntake() {
        intake = new Intake(Robot.isReal() ? new IntakeIOTalonFX() : new IntakeIOSim());
        intake.setDefaultCommand(intake.setSpinPercentageOutput(0));
    }

    private IntakeShoulder intakeShoulder;
    private void createIntakeShoulder() {
        intakeShoulder = new IntakeShoulder(Robot.isReal() ? new IntakeShoulderIOTalonFX() : new IntakeShoulderIOSim());
        intakeShoulder.setDefaultCommand(intakeShoulder.setGatePosition(IntakeConstants.OPEN_POSITION));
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
