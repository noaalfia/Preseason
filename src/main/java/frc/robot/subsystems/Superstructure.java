package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.utils.AllianceFlip;
import frc.robot.AimAtPose;
import frc.robot.FieldConstants;
import frc.robot.Constants.AimConstants;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.commands.CloseAndHoldIntake;
import frc.robot.commands.DriveToClimbPose;
import frc.robot.commands.HybridRunToPose;
import frc.robot.commands.PoseToPointPIDF;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.IntakeShoulder.IntakeShoulder;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.SOTM.FeedCalculator;
import frc.robot.subsystems.SOTM.ShooterState;
import frc.robot.subsystems.SOTM.SOTM;
import frc.robot.Constants.SOTMConstants;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.Drivebase.Swerve;

public class Superstructure extends SubsystemBase {
    private final Indexer indexer;
    private final Shooter shooter;
    private final Intake intake;
    private final IntakeShoulder intakeShoulder;
    private final Swerve swerve;
    private final Hood hood;
    private final SOTM sotm;

    public Trigger readyToShootTrigger;

    public Superstructure(Indexer indexer, Hood hood, Shooter shooter, Intake intake, IntakeShoulder intakeShoulder, Swerve swerve, SOTM sotm) {
        this.indexer = indexer;
        this.hood = hood;
        this.shooter = shooter;
        this.intake = intake;
        this.intakeShoulder = intakeShoulder;
        this.swerve = swerve;
        this.sotm = sotm;

        readyToShootTrigger = new Trigger(
            () -> shooter.isAtSetPoint() && hood.isAtSetPoint() && sotm.isHeadingOnTarget()
        );
    }

    public Command scoreUpClose() {
        return new ParallelDeadlineGroup(
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, IndexerConstants.SHOOTER_POWER, IndexerConstants.SPIN_INTAKE_POWER),
                    new CloseAndHoldIntake(intakeShoulder)
                )
            ),
            hood.setBothAngle(HoodConstants.UP_CLOSE_SCORING_ANGLE),
            shooter.setBothVelocity(ShooterConstants.UP_CLOSE_SCORING_VELOCITY)

        );
    }

    public Command defaultPosition() {
        return new ParallelDeadlineGroup(
            hood.setBothAngle(HoodConstants.MIN_ANGLE),
            shooter.setBothVelocity(ShooterConstants.IDLE_VELOCITY),
            indexer.setAllIndexer(0, 0, 0)
        );
    }

    public Command preShoot() {
        return new ParallelCommandGroup(
            shooter.setBothVelocity(ShooterConstants.IDLE_VELOCITY)
        );
    }

    public Command preScoreAuto() {
        return Commands.parallel(
            shooter.setBothVelocity(ShooterConstants.PRE_SHOOT_AUTO),
            hood.setBothAngle(HoodConstants.PRE_SHOOT_ANGLE_AUTO)
        );
    }

    public Command sotmShoot(PS5Controller joystick) {
        return new ParallelCommandGroup(
            shooter.setBothVelocity((sotm::getFlywheelVelocityRps)),
            sotm.aimCommand(joystick, false).get(),
            hood.setBothAngle(sotm::getHoodAngle),
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint() && sotm.isHeadingOnTarget()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, -1, 1),
                    new CloseAndHoldIntake(intakeShoulder),
                    intake.setSpinPercentageOutput(0.2)
                )    
            )
        );
    }

    public Command shootTrench(PS5Controller joystick) {
        return new ParallelCommandGroup(
            shooter.setBothVelocity(42.620),
            hood.setBothAngle(60.357),
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, -1, 1),
                    new CloseAndHoldIntake(intakeShoulder)

                )
            )
        );
    }

    public Command shootClose(PS5Controller joystick) {
        return new ParallelCommandGroup(
            shooter.setBothVelocity(27.902),
            hood.setBothAngle(70),
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, -1, 1),
                    new CloseAndHoldIntake(intakeShoulder)
                )
            )
        );
    }

    public Command sotmShootAuto(PS5Controller joystick) {
        return new ParallelCommandGroup(
            shooter.setBothVelocity(sotm::getFlywheelVelocityRps),
            sotm.aimCommand(joystick, true).get(),
            hood.setBothAngle(sotm::getHoodAngle),
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint() && sotm.isHeadingOnTarget()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, -1, 1),
                    new CloseAndHoldIntake(intakeShoulder),
                    intake.setSpinPercentageOutput(0.2)
                )
            )
        );
    }

    public Command sotmShootSmall(PS5Controller joystick) {
        return new ParallelCommandGroup(
            shooter.setBothVelocity(sotm::getFlywheelVelocityRps),
            sotm.aimCommand(joystick, false).get(),
            hood.setBothAngle(sotm::getHoodAngle),
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint() && sotm.isHeadingOnTarget()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, -1, 0.6),
                    intakeShoulder.setGatePercentageOutput(0.18),
                    intake.setSpinPercentageOutput(0.2)
                )
            )
        );
    }

    public Command sotmShootWithMap(PS5Controller joystick) {
        return new ParallelCommandGroup(
            shooter.setBothVelocity(sotm::getFlywheelVelocityRps),
            sotm.aimCommand(joystick, false).get(),
            hood.setBothAngle(sotm::getHoodAngle),
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint() && sotm.isHeadingOnTarget()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, -1, IndexerConstants.SPIN_INTAKE_POWER),
                    new WaitCommand(0.5).andThen(intakeShoulder.setGatePercentageOutput(() -> getShootGateSpeed())),
                    intake.setSpinPercentageOutput(0.3)
                )
            )
        );
    }

    public Command shootAuto() {
        return new ParallelCommandGroup(
            hood.setBothAngle(sotm::getHoodAngle),
            shooter.setBothVelocity(sotm::getFlywheelVelocityRps),
            new SequentialCommandGroup(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint()),
                new ParallelCommandGroup(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, -1, IndexerConstants.SPIN_INTAKE_POWER),
                    new CloseAndHoldIntake(intakeShoulder),
                    intake.setSpinPercentageOutput(0.05)
                )
            )
        );
    }

    public Command testing() {
            return new ParallelCommandGroup(
                // new CloseAndHoldIntake(intakeShoulder),
                intake.setSpinPercentageOutput(0.4),
                indexer.setAllIndexer(
                    IndexerConstants.DORITO_INTAKE_POWER, 
                    IndexerConstants.SHOOTER_POWER, 
                    IndexerConstants.SPIN_INTAKE_POWER
                )
            );
        }

    private double getShootGateSpeed() {
        double distance = AimAtPose.getDistanceFromTarget(swerve.getState().Pose).getNorm();
        return IntakeConstants.GATE_SPEED_MAP.get(distance);
    }

    private double getFeedGateSpeed() {
        double distance = AimAtPose.getFeedDistance(swerve.getState().Pose);
        return IntakeConstants.GATE_SPEED_MAP.get(distance);
    }

    private ShooterState getFeedState() {
        ChassisSpeeds robotSpeeds = swerve.getState().Speeds;
        ChassisSpeeds fieldSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(robotSpeeds, swerve.getState().Pose.getRotation());
        return FeedCalculator.calculate(swerve.getState().Pose, fieldSpeeds);
    }

    private double feedToMotorRps(double exitVelocityMs) {
        return (exitVelocityMs / (2 * Math.PI * SOTMConstants.FLYWHEEL_RADIUS)) * SOTMConstants.FLYWHEEL_GEAR_RATIO * SOTMConstants.POWER_CONSTANT;
    }

    public Command feed(PS5Controller joystick) {
        return Commands.parallel(
            new PoseToPointPIDF(swerve, joystick, () -> FeedCalculator.calculate(swerve.getState().Pose, swerve.getState().Speeds), true, false),
            shooter.setBothVelocity(() -> ShooterConstants.FEED_VELOCITY_MAP.get(AimAtPose.getFeedDistance(swerve.getState().Pose))),
            hood.setBothAngle(() -> HoodConstants.HOOD_ANGLE_MAP_FEED.get(AimAtPose.getFeedDistance(swerve.getState().Pose))),
            Commands.sequence(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint()),
                Commands.parallel(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, IndexerConstants.SHOOTER_POWER, IndexerConstants.SPIN_INTAKE_POWER),
                    new CloseAndHoldIntake(intakeShoulder)
                )
            )
        );
    }
    

    public Command feedWithMap(PS5Controller joystick) {
        return Commands.parallel(
            new PoseToPointPIDF(swerve, joystick, () -> AllianceFlip.apply(AimAtPose.getFeedPose(swerve.getState().Pose))),
            shooter.setBothVelocity(() -> ShooterConstants.FEED_VELOCITY_MAP.get(AimAtPose.getFeedDistance(swerve.getState().Pose))),
            hood.setBothAngle(() -> HoodConstants.HOOD_ANGLE_MAP_FEED.get(AimAtPose.getFeedDistance(swerve.getState().Pose))),
            Commands.sequence(
                new WaitUntilCommand(() -> shooter.isAtSetPoint() && hood.isAtSetPoint()),
                Commands.parallel(
                    indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, IndexerConstants.SHOOTER_POWER, IndexerConstants.SPIN_INTAKE_POWER),
                    new WaitCommand(1).andThen(intakeShoulder.setGatePercentageOutput(() -> getFeedGateSpeed()))
                )
            )
        );
    }

    @Override
    public void periodic(){
        double distance = AimAtPose.getDistanceFromTarget(swerve.getState().Pose).getNorm();

        Logger.recordOutput("Superstructure/Distance From Hub", distance);
        Logger.recordOutput("Superstructure/Distance From Right Trench", swerve.getState().Pose.getTranslation().getDistance(FieldConstants.RightTrench.middle.toTranslation2d()));
        Logger.recordOutput("Superstructure/Distance From Left Trench", swerve.getState().Pose.getTranslation().getDistance(FieldConstants.LeftTrench.middle.toTranslation2d()));
        Logger.recordOutput("Superstructure/Static Map Hood Angle Deg", AimAtPose.getHoodAngleFromDistance(swerve.getState().Pose));
        Logger.recordOutput("Superstructure/Static Map Velocity RPS", ShooterConstants.SHOOTER_VELOCITY_MAP.get(distance));
        Logger.recordOutput("Superstructure/SOTM Velocity RPS", sotm.getFlywheelVelocityRps());
        Logger.recordOutput("Superstructure/Heading Error Deg", sotm.getHeadingErrorDeg());
        Logger.recordOutput("Superstructure/Heading On Target", sotm.isHeadingOnTarget());
        Logger.recordOutput("Superstructure/Shooter At Setpoint", shooter.isAtSetPoint());
        Logger.recordOutput("Superstructure/SOTM Hood Angle Deg", sotm.getHoodAngle());
        Logger.recordOutput("Superstructure/Hood At Setpoint", hood.isAtSetPoint());

        Logger.recordOutput("Superstructure/feed distance right",AimAtPose.getDistanceFromTargetForFeed(swerve.getState().Pose,AimConstants.RIGHT_FEED_TARGET_POSE));
        Logger.recordOutput("Superstructure/feed distance left",AimAtPose.getDistanceFromTargetForFeed(swerve.getState().Pose, AimConstants.LEFT_FEED_TARGET_POSE));
        Logger.recordOutput("Superstructure/Ready To Shoot", shooter.isAtSetPoint() && hood.isAtSetPoint() && sotm.isHeadingOnTarget());

    }

}
