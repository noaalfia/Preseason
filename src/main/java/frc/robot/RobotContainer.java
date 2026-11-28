package frc.robot;

import java.util.List;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.JoystickConstants.JoystickButtons;
import frc.lib.utils.AllianceFlip;
import frc.robot.Constants.AimConstants;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.JoystickConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.RobotDrivetrain;
import frc.robot.Constants.VisionConstants;
import frc.robot.Constants.DToTConstants;
import frc.robot.subsystems.Superstructure;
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
import frc.robot.subsystems.Dashboard.DashboardManager;
import frc.robot.subsystems.SOTM.SOTM;
import frc.robot.subsystems.SOTM.SOTMCalculator;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.Shooter.ShooterIOSim;
import frc.robot.subsystems.Shooter.ShooterIOTalonFX;
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.subsystems.Drivebase.TunerConstantsA;
import frc.robot.subsystems.Drivebase.TunerConstantsB;
import frc.robot.subsystems.vision.limelight.LimelightIOGeneric;
import frc.robot.subsystems.vision.limelight.LimelightMT2;
import frc.robot.subsystems.vision.limelight.StdDevsCalculator;
import frc.robot.commands.DriveToTower;
import frc.robot.commands.DriveToTrench;
import frc.robot.commands.IntakeHeadingSnap;

import org.littletonrobotics.junction.Logger;

public class RobotContainer {
    private final PS5Controller joystick = new PS5Controller(JoystickConstants.JOYSTICK_PORT);

	private SendableChooser<PathPlannerAuto> autoChooserPath;
	private SendableChooser<Command> autoChooser;

    private Swerve drivetrain;
	private final Superstructure superstructure;
	private final Indexer indexer;
	private final Shooter shooter;
	private final Intake intake;
	private final IntakeShoulder intakeShoulder;
	private final Hood hood;
	private final SOTM sotm;
	private final AimAtPose aimAtPose;
	private final DashboardManager dashboardManager;

    Supplier<Translation2d> hubPoseSupplier = () -> AllianceFlip.apply(FieldConstants.Hub.innerCenterPoint.toTranslation2d());

	public RobotContainer() {
    	if(SwerveConstants.CURRENT_DRIVETRAIN == RobotDrivetrain.DrivetrainA) {
			drivetrain = TunerConstantsA.createDrivetrain(
				List.of(
						new LimelightMT2(	
								new LimelightIOGeneric(VisionConstants.LIMELIGHT_A_NAME),
								new StdDevsCalculator()::calculateSTDDevsMT2,
								() -> drivetrain.getState().Pose.getRotation()
						),
						new LimelightMT2(
							new LimelightIOGeneric(VisionConstants.LIMELIGHT_B_NAME),
							new StdDevsCalculator()::calculateSTDDevsMT2,
							() -> drivetrain.getState().Pose.getRotation()
						)
				)
			);

		} else {
			drivetrain = TunerConstantsB.createDrivetrain(
				List.of(
					new LimelightMT2(
							new LimelightIOGeneric(VisionConstants.LIMELIGHT_B_NAME),
							new StdDevsCalculator()::calculateSTDDevsMT2,
							() -> drivetrain.getPigeon2().getRotation2d()
					)
				)
			);

		}

		indexer = new Indexer(Robot.isReal() ? new IndexerIOTalonFX() : new IndexerIOSim());
		shooter = new Shooter(Robot.isReal() ? new ShooterIOTalonFX() : new ShooterIOSim());
		intake = new Intake(Robot.isReal() ? new IntakeIOTalonFX() : new IntakeIOSim());
		intakeShoulder = new IntakeShoulder(Robot.isReal() ? new IntakeShoulderIOTalonFX() : new IntakeShoulderIOSim());
		hood = new Hood(Robot.isReal() ? new HoodIOTalonFX() : new HoodIOSim());
		sotm = new SOTM(drivetrain);
		dashboardManager = new DashboardManager();

		superstructure = new Superstructure(indexer, hood, shooter, intake, intakeShoulder, drivetrain, sotm);
		aimAtPose = new AimAtPose();

		indexer.setDefaultCommand(indexer.setAllIndexer(IndexerConstants.DORITO_REST_POWER, IndexerConstants.SHOOTER_REST_POWER, IndexerConstants.SPIN_REST_POWER));
		shooter.setDefaultCommand(shooter.setBothVelocity(0));
		hood.setDefaultCommand(hood.setBothAngle(HoodConstants.MIN_ANGLE));
		intake.setDefaultCommand(intake.setSpinPercentageOutput(0));
		intakeShoulder.setDefaultCommand(intakeShoulder.setGatePosition(IntakeConstants.OPEN_POSITION));

		NamedCommands.registerCommand("preScoreAuto", superstructure.preScoreAuto().withTimeout(0.0));
		NamedCommands.registerCommand("shootAutogg", (superstructure.sotmShoot(joystick).withTimeout(4)));
		NamedCommands.registerCommand("shootAutoSOTM", superstructure.sotmShootAuto(joystick).until(() -> intakeShoulder.isIntakeClosed()));
		NamedCommands.registerCommand("IntakeSpin", intake.setSpinPercentageOutput(IntakeConstants.INTAKE_POWER).withTimeout(0.0));
		NamedCommands.registerCommand("IntakeClose", intakeShoulder.setGatePosition(IntakeConstants.CLOSE_POSITION).withTimeout(0.0));
		NamedCommands.registerCommand("UsePathplanner", Commands.runOnce(() -> PPHolonomicDriveController.clearFeedbackOverrides()).withTimeout(0.0));
		NamedCommands.registerCommand("IntakeAutoRung", Commands.parallel(
		 	intakeShoulder.setGatePosition(IntakeConstants.OPEN_POSITION),
		 	intake.setSpinPercentageOutput(IntakeConstants.INTAKE_POWER)
		 ).withTimeout(0.0));
		NamedCommands.registerCommand("DefaultPosition", superstructure.defaultPosition().withTimeout(0.0));
		NamedCommands.registerCommand("OverideRotation", Commands.runOnce(() -> PPHolonomicDriveController.overrideRotationFeedback(() -> {return SOTMCalculator.calculate(() -> drivetrain.getState().Pose, () -> drivetrain.getState().Speeds).get().targetHeading.getRadians();})));
		autoChooserPath = new SendableChooser<>();


		autoChooser = AutoBuilder.buildAutoChooser();
		autoChooser.addOption("Right2C", new PathPlannerAuto("Right 2C", true));
		autoChooser.addOption("Left2C", new PathPlannerAuto("Right 2C", false));
		autoChooser.addOption("Bump Right", new PathPlannerAuto("BUMP", true));
		
		autoChooser.addOption("BUMP NEW LEFT", new PathPlannerAuto("BUMP NEW", false));
		autoChooser.addOption("BUMP NEW RIGHT", new PathPlannerAuto("BUMP NEW", true));
		autoChooser.addOption("BUMP NEW 2C LEFT", new PathPlannerAuto("BUMP NEW 2C", false));
		autoChooser.addOption("BUMP NEW 2C RIGHT", new PathPlannerAuto("BUMP NEW 2C", true));
		autoChooser.addOption("BUMP NEW 2C OPTI LEFT", new PathPlannerAuto("BUMP NEW 2C OPTI", false));
		autoChooser.addOption("BUMP NEW 2C OPTI RIGHT", new PathPlannerAuto("BUMP NEW 2C OPTI", true));
		
		SmartDashboard.putData(autoChooser);
    	configureBindings();

	}

	private void configureBindings() {
		SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
				.withDeadband(SwerveConstants.MAX_SPEED * 0.1)
				.withRotationalDeadband(SwerveConstants.MAX_SPEED * 0.1)
				.withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

		drivetrain.setDefaultCommand(
			drivetrain.applyRequest(() -> drive.withVelocityX(joystick.getLeftY() * SwerveConstants.MAX_SPEED * -1)
					.withVelocityY(
						joystick.getLeftX() * SwerveConstants.MAX_SPEED * -1)
					.withRotationalRate(joystick.getRightX() * SwerveConstants.MAX_ANGULAR_RATE * -1)
			)
		);

		Logger.recordOutput("Hub Position", hubPoseSupplier.get());
		Logger.recordOutput("Blah", FieldConstants.LinesVertical.allianceZone);
		Logger.recordOutput("right feed target", AimConstants.RIGHT_FEED_TARGET_POSE);
		Logger.recordOutput("left feed target", AimConstants.LEFT_FEED_TARGET_POSE);

		Logger.recordOutput("Auto Aim Command/Distance From Hub", AimAtPose.getDistanceFromTarget(drivetrain.getState().Pose).getNorm());
		// new JoystickButton(joystick, JoystickButtons.Option.buttonIndex).onTrue(drivetrain.runOnce(() -> drivetrain.resetGyro()));
		new JoystickButton(joystick, JoystickButtons.Option.buttonIndex).onTrue(drivetrain.runOnce(() -> drivetrain.resetRotation()));
		driverConfig();
	}

	public Command getAutonomousCommand() {
		// autoChooser.setDefaultOption("Auto", autoChooserPath.getSelected());
		// drivetrain.getPigeon2().setYaw(autoChooserPath.getSelected().getStartingPose().getRotation().getDegrees());

		return autoChooser.getSelected();
		
	}

    private void sysIdRunConfiguration() {
        new POVButton(joystick, 270).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        new POVButton(joystick, 180).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        new POVButton(joystick, 90).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));
        new POVButton(joystick, 0).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));

		SwerveRequest.ApplyRobotSpeeds applyRobotSpeeds = new SwerveRequest.ApplyRobotSpeeds();
		applyRobotSpeeds.withDriveRequestType(com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType.Velocity);

		new JoystickButton(joystick, JoystickButtons.Square.buttonIndex).whileTrue(drivetrain.applyRequest(() -> applyRobotSpeeds.withSpeeds(new ChassisSpeeds(4, 0, 0))));

        new JoystickButton(joystick, JoystickButtons.Option.buttonIndex).onTrue(new InstantCommand(()->SignalLogger.start()));
        new JoystickButton(joystick, JoystickButtons.Share.buttonIndex).onTrue(new InstantCommand(()->SignalLogger.stop()));
    }

	public void driverConfig() {
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.L2.buttonIndex).whileTrue(intakeShoulder.setGatePosition(IntakeConstants.OPEN\][_POSITION));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.R1.buttonIndex).whileTrue(superstructure.sotmShoot(joystick));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.R1.buttonIndex).whileTrue(shooter.setBothVelocity(25).alongWith(indexer.setAllIndexer(IndexerConstants.DORITO_INTAKE_POWER, IndexerConstants.SHOOTER_POWER, IndexerConstants.SPIN_INTAKE_POWER).alongWith(hood.setBothAngle(60))));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.Square.buttonIndex).whileTrue(superstructure.shootTrench(joystick));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.Triangle.buttonIndex).whileTrue(superstructure.shootClose(joystick));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.L1.buttonIndex).whileTrue(superstructure.feed(joystick));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.Cross.buttonIndex).whileTrue(indexer.setAllIndexer(1, -1, 1));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.Circle.buttonIndex).whileTrue(intakeShoulder.setGatePosition(IntakeConstants.CLOSE_POSITION));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.Triangle.buttonIndex).whileTrue(intakeShoulder.resetShoulderPosition());
		new JoystickButton(joystick, JoystickConstants.JoystickButtons.L2.buttonIndex).whileTrue(intake.setSpinPercentageOutput(IntakeConstants.INTAKE_POWER).alongWith(new IntakeHeadingSnap(drivetrain, joystick)));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.L2.buttonIndex).whileTrue(indexer.setAllIndexer(-1, 1, 0))
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.R2.buttonIndex).whileTrue(DriveToTrench.goUnderTrench(drivetrain, () -> joystick.getLeftX(), () -> joystick.getLeftY()));
		// new JoystickButton(joystick, JoystickButtons.R2.buttonIndex).whileTrue(DriveToTower.goUnderTower(drivetrain, intake, intakeShoulder));
		// new JoystickButton(joystick, JoystickConstants.JoystickButtons.L2.buttonIndex).whileTrue(intakeShoulder.close());
		new JoystickButton(joystick, JoystickConstants.JoystickButtons.R2.buttonIndex).whileTrue(intakeShoulder.open());



	}
	
}
