package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.HybridRunToPoseConstants;
import frc.robot.Constants.SetpointGeneratorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.Drivebase.Swerve;
import frc.robot.subsystems.Drivebase.SwerveSetpointGenerator;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

/**
 * Advanced Swerve Control Command - The "Hybrid 254" Approach
 * 
 * This command implements a three-layer control architecture:
 * 
 * Layer 1: Intent Generator (Outer Loop)
 *   - ProfiledPIDController for exponential motion profiling
 *   - Calculates the ideal chassis velocity to reach the target pose
 *   - Uses velocity feedforward for "snappier" profiles
 * 
 * Layer 2: Skew Correction (Discretization)
 *   - Corrects for robot drift during simultaneous translation and rotation
 *   - Projects the robot's pose forward by dt and aims modules at where robot WILL be
 * 
 * Layer 3: Kinematic Setpoint Generator (The Optimizer)
 *   - Ensures no command violates physical steering limits
 *   - If a module cannot rotate to target angle in time, slows the drive motor
 *   - Implements cosine scaling to prevent wheel scrub
 * 
 * Benefits over naive PID:
 *   - No wheel scrub/slip from instantaneous direction changes
 *   - Reduced brownouts from fighting friction
 *   - Better odometry accuracy (less wheel slip)
 *   - Can use more aggressive PID gains
 */
public class HybridRunToPose extends Command {
    // Subsystem
    private final Swerve swerve;
    
    // Target supplier
    private final Supplier<Pose2d> targetPoseSupplier;
    
    // Layer 1: ProfiledPID Controllers (Intent Generator)
    private final ProfiledPIDController xController;
    private final ProfiledPIDController yController;
    private final ProfiledPIDController thetaController;
    
    // Layer 3: Kinematic Setpoint Generator
    private final SwerveSetpointGenerator setpointGenerator;
    private final SwerveDriveKinematics kinematics;
    
    // Control loop timing
    private final double dt = SetpointGeneratorConstants.LOOP_PERIOD_SECONDS;
    
    /**
     * Creates a HybridRunToPose command with default constraints.
     * 
     * @param swerve The swerve subsystem
     * @param targetPoseSupplier Supplier for the target pose (allows dynamic targets)
     */
    public HybridRunToPose(Swerve swerve, Supplier<Pose2d> targetPoseSupplier) {
        this(swerve, targetPoseSupplier,
             HybridRunToPoseConstants.MAX_TRANSLATION_VELOCITY,
             HybridRunToPoseConstants.MAX_TRANSLATION_ACCELERATION,
             HybridRunToPoseConstants.MAX_ANGULAR_VELOCITY,
             HybridRunToPoseConstants.MAX_ANGULAR_ACCELERATION);

    }
    
    /**
     * Creates a HybridRunToPose command with custom velocity/acceleration limits.
     * 
     * @param swerve The swerve subsystem
     * @param targetPoseSupplier Supplier for the target pose
     * @param maxVelocity Maximum translation velocity in m/s
     * @param maxAcceleration Maximum translation acceleration in m/s²
     * @param maxAngularVelocity Maximum angular velocity in rad/s
     * @param maxAngularAcceleration Maximum angular acceleration in rad/s²
     */
    public HybridRunToPose(
            Swerve swerve,
            Supplier<Pose2d> targetPoseSupplier,
            double maxVelocity,
            double maxAcceleration,
            double maxAngularVelocity,
            double maxAngularAcceleration) {
        
        this.swerve = swerve;
        this.targetPoseSupplier = targetPoseSupplier;
        
        // Create translation constraints
        TrapezoidProfile.Constraints translationConstraints = 
            new TrapezoidProfile.Constraints(maxVelocity, maxAcceleration);
        
        // Create rotation constraints
        TrapezoidProfile.Constraints rotationConstraints = 
            new TrapezoidProfile.Constraints(maxAngularVelocity, maxAngularAcceleration);
        
        // Layer 1: ProfiledPID Controllers
        this.xController = new ProfiledPIDController(
            HybridRunToPoseConstants.TRANSLATION_X_KP,
            HybridRunToPoseConstants.TRANSLATION_X_KI,
            HybridRunToPoseConstants.TRANSLATION_X_KD,
            translationConstraints
        );
        
        this.yController = new ProfiledPIDController(
            HybridRunToPoseConstants.TRANSLATION_Y_KP,
            HybridRunToPoseConstants.TRANSLATION_Y_KI,
            HybridRunToPoseConstants.TRANSLATION_Y_KD,
            translationConstraints
        );
        
        this.thetaController = new ProfiledPIDController(
            HybridRunToPoseConstants.ROTATION_KP,
            HybridRunToPoseConstants.ROTATION_KI,
            HybridRunToPoseConstants.ROTATION_KD,
            rotationConstraints
        );
        
        // Configure tolerances
        xController.setTolerance(
            HybridRunToPoseConstants.TRANSLATION_X_TOLERANCE,
            HybridRunToPoseConstants.TRANSLATION_VELOCITY_TOLERANCE
        );
        yController.setTolerance(
            HybridRunToPoseConstants.TRANSLATION_Y_TOLERANCE,
            HybridRunToPoseConstants.TRANSLATION_VELOCITY_TOLERANCE
        );
        thetaController.setTolerance(
            HybridRunToPoseConstants.ROTATION_TOLERANCE,
            HybridRunToPoseConstants.ROTATION_VELOCITY_TOLERANCE
        );
        
        // Enable continuous input for rotation (-π to π)
        thetaController.enableContinuousInput(-Math.PI, Math.PI);
        
        // Get kinematics from swerve - using module locations
        this.kinematics = createKinematicsFromSwerve();
        
        // Layer 3: Setpoint Generator
        this.setpointGenerator = new SwerveSetpointGenerator(kinematics);
        
        addRequirements(swerve);

    }
    
    /**
     * Creates a SwerveDriveKinematics from the swerve module locations.
     * Uses the TunerConstants module positions.
     */
    private SwerveDriveKinematics createKinematicsFromSwerve() {
        // Get module locations from TunerConstants
        // These match the module order in the drivetrain
        return new SwerveDriveKinematics(
            new edu.wpi.first.math.geometry.Translation2d(
                frc.robot.subsystems.Drivebase.TunerConstantsB.FrontLeft.LocationX,
                frc.robot.subsystems.Drivebase.TunerConstantsB.FrontLeft.LocationY
            ),
            new edu.wpi.first.math.geometry.Translation2d(
                frc.robot.subsystems.Drivebase.TunerConstantsB.FrontRight.LocationX,
                frc.robot.subsystems.Drivebase.TunerConstantsB.FrontRight.LocationY
            ),
            new edu.wpi.first.math.geometry.Translation2d(
                frc.robot.subsystems.Drivebase.TunerConstantsB.BackLeft.LocationX,
                frc.robot.subsystems.Drivebase.TunerConstantsB.BackLeft.LocationY
            ),
            new edu.wpi.first.math.geometry.Translation2d(
                frc.robot.subsystems.Drivebase.TunerConstantsB.BackRight.LocationX,
                frc.robot.subsystems.Drivebase.TunerConstantsB.BackRight.LocationY
            )
        );

    }
    
    @Override
    public void initialize() {
        // Reset controllers to clear any accumulated state
        xController.reset(swerve.getState().Pose.getX());
        yController.reset(swerve.getState().Pose.getY());
        thetaController.reset(swerve.getState().Pose.getRotation().getRadians());
        
        // Set initial goals
        Pose2d target = targetPoseSupplier.get();
        xController.setGoal(target.getX());
        yController.setGoal(target.getY());
        thetaController.setGoal(target.getRotation().getRadians());

    }
    
    @Override
    public void execute() {
        Pose2d currentPose = swerve.getState().Pose;
        Pose2d targetPose = targetPoseSupplier.get();
        
        // Update goals in case target is dynamic
        xController.setGoal(targetPose.getX());
        yController.setGoal(targetPose.getY());
        thetaController.setGoal(targetPose.getRotation().getRadians());
        
        // ========================================
        // HARD STOP: Prevent terminal oscillation ("jitter")
        // ========================================
        // When all controllers are at goal, immediately cut power to prevent
        // the PID from fighting static friction (kS) to correct microscopic errors.
        if (xController.atGoal() && yController.atGoal() && thetaController.atGoal()) {
            SwerveRequest.RobotCentric stopRequest = new SwerveRequest.RobotCentric()
                .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
                .withVelocityX(0)
                .withVelocityY(0)
                .withRotationalRate(0);
            swerve.setControl(stopRequest);
            return;

        }
        
        // ========================================
        // LAYER 1: Intent Generator (ProfiledPID + Feedforward)
        // ========================================
        
        // Calculate PID output
        double xPidOutput = xController.calculate(currentPose.getX());
        double yPidOutput = yController.calculate(currentPose.getY());
        double thetaPidOutput = thetaController.calculate(currentPose.getRotation().getRadians());
        
        // Add velocity feedforward from the profile
        // This is the "exponential" feel - utilizing profile velocity setpoints
        double xVelocityFF = xController.getSetpoint().velocity * HybridRunToPoseConstants.TRANSLATION_KV;
        double yVelocityFF = yController.getSetpoint().velocity * HybridRunToPoseConstants.TRANSLATION_KV;
        double thetaVelocityFF = thetaController.getSetpoint().velocity * HybridRunToPoseConstants.ROTATION_KV;
        
        // Combine PID + Feedforward for final velocities
        double xSpeed = xPidOutput + xVelocityFF;
        double ySpeed = yPidOutput + yVelocityFF;
        double thetaSpeed = thetaPidOutput + thetaVelocityFF;
        
        // Create field-relative chassis speeds
        ChassisSpeeds fieldRelativeSpeeds = new ChassisSpeeds(xSpeed, ySpeed, thetaSpeed);
        
        // Convert to robot-relative for the setpoint generator
        ChassisSpeeds robotRelativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
            fieldRelativeSpeeds,
            currentPose.getRotation()
        );
        
        // ========================================
        // LAYER 2: Skew Correction (Discretization)
        // ========================================
        // This corrects for the robot moving while rotating during the control loop
        // We aim the modules at where the robot WILL be, not where it IS
        ChassisSpeeds discretizedSpeeds = ChassisSpeeds.discretize(robotRelativeSpeeds, dt);
        
        // ========================================
        // LAYER 3: Kinematic Optimization (254 Filter)
        // ========================================
        // Get current module states from the swerve subsystem
        SwerveModuleState[] currentModuleStates = getModuleStates();
        
        // Apply kinematic constraints
        SwerveModuleState[] optimizedStates = setpointGenerator.generate(
            discretizedSpeeds,
            currentModuleStates,
            dt
        );
        
        // ========================================
        // Apply to Swerve
        // ========================================
        setModuleStates(optimizedStates);
        
        // Logging for tuning/debugging
        logControllerState(targetPose, currentPose, discretizedSpeeds);

    }
    
    /**
     * Gets the current module states from the swerve subsystem.
     * Converts from CTRE's module state format to WPILib format.
     */
    private SwerveModuleState[] getModuleStates() {
        var ctreModules = swerve.getState().ModuleStates;
        SwerveModuleState[] states = new SwerveModuleState[ctreModules.length];
        
        for (int i = 0; i < ctreModules.length; i++) {
            states[i] = new SwerveModuleState(
                ctreModules[i].speedMetersPerSecond,
                ctreModules[i].angle  // CTRE's angle is already a Rotation2d
            );
        }
        
        return states;

    }
    
    /**
     * Sets the module states on the swerve subsystem.
     * Uses CTRE's RobotCentric request with velocity control.
     */
    private void setModuleStates(SwerveModuleState[] states) {
        // Convert back to ChassisSpeeds for the swerve request
        ChassisSpeeds speeds = kinematics.toChassisSpeeds(states);
        
        // Use CTRE's RobotCentric request for robot-relative speeds
        SwerveRequest.RobotCentric request = new SwerveRequest.RobotCentric()
            .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond);
        
        swerve.setControl(request);

    }
    
    /**
     * Logs controller state for tuning and debugging.
     */
    private void logControllerState(Pose2d target, Pose2d current, ChassisSpeeds speeds) {
        Logger.recordOutput("HybridRunToPose/AngularVelocity", speeds.omegaRadiansPerSecond);
        Logger.recordOutput("HybridRunToPose/ErrorY", target.getY() - current.getY());
        Logger.recordOutput("HybridRunToPose/ErrorX", target.getX() - current.getX());
        Logger.recordOutput("HybridRunToPose/VelocityX", speeds.vxMetersPerSecond);
        Logger.recordOutput("HybridRunToPose/VelocityY", speeds.vyMetersPerSecond);
        Logger.recordOutput("HybridRunToPose/AtGoal", isFinished());
        Logger.recordOutput("HybridRunToPose/CurrentPose", current);
        Logger.recordOutput("HybridRunToPose/TargetPose", target);
        Logger.recordOutput("HybridRunToPose/ErrorTheta", 
            target.getRotation().minus(current.getRotation()).getRadians());
        
        // Log profile setpoints for tuning
        Logger.recordOutput("HybridRunToPose/XSetpointPosition", xController.getSetpoint().position);
        Logger.recordOutput("HybridRunToPose/XSetpointVelocity", xController.getSetpoint().velocity);
        Logger.recordOutput("HybridRunToPose/YSetpointPosition", yController.getSetpoint().position);
        Logger.recordOutput("HybridRunToPose/YSetpointVelocity", yController.getSetpoint().velocity);
    }
    
    @Override
    public boolean isFinished() {
        return xController.atGoal() && yController.atGoal() && thetaController.atGoal();
        
    }
    
    @Override
    public void end(boolean interrupted) {
        // Stop the robot using RobotCentric request with zero velocities
        SwerveRequest.RobotCentric stopRequest = new SwerveRequest.RobotCentric()
            .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
            .withVelocityX(0)
            .withVelocityY(0)
            .withRotationalRate(0);
        
        swerve.setControl(stopRequest);

    }

}