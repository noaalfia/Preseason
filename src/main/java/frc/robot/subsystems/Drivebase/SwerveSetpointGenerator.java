package frc.robot.subsystems.Drivebase;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants.SetpointGeneratorConstants;

/**
 * Kinematically Constrained Optimization Layer (254/1678 Architecture)
 * 
 * This class filters chassis commands through the physical limits of the swerve modules
 * before sending them to the motors. It prevents:
 * - Wheel scrub/slip from commanding instantaneous direction changes
 * - Brownouts from high current draw when fighting friction
 * - Odometry drift from wheel slip during aggressive maneuvers
 * 
 * The core algorithm:
 * 1. Convert desired ChassisSpeeds to ideal module states
 * 2. For each module, check if steering error exceeds what's physically achievable
 * 3. If saturated, clamp the angle and apply cosine scaling to the drive velocity
 * 4. Desaturate wheel speeds to maintain motion vector
 */
public class SwerveSetpointGenerator {
    
    private final SwerveDriveKinematics kinematics;
    private final double maxSteerVelocityRadPerSec;
    private final double maxDriveVelocityMps;
    
    /**
     * Constructs a SwerveSetpointGenerator with the given kinematics and default limits.
     * 
     * @param kinematics The SwerveDriveKinematics for converting chassis speeds to module states
     */
    public SwerveSetpointGenerator(SwerveDriveKinematics kinematics) {
        this(kinematics, 
             SetpointGeneratorConstants.MAX_STEER_VELOCITY_RAD_PER_SEC,
             SetpointGeneratorConstants.MAX_DRIVE_VELOCITY_MPS);
    }
    
    /**
     * Constructs a SwerveSetpointGenerator with custom limits.
     * 
     * @param kinematics The SwerveDriveKinematics for converting chassis speeds to module states
     * @param maxSteerVelocityRadPerSec Maximum physical steering velocity in rad/s
     * @param maxDriveVelocityMps Maximum drive velocity in m/s
     */
    public SwerveSetpointGenerator(
            SwerveDriveKinematics kinematics,
            double maxSteerVelocityRadPerSec,
            double maxDriveVelocityMps) {
        this.kinematics = kinematics;
        this.maxSteerVelocityRadPerSec = maxSteerVelocityRadPerSec;
        this.maxDriveVelocityMps = maxDriveVelocityMps;
    }
    
    /**
     * Optimizes the desired chassis speeds through kinematic constraints.
     * This is the core "254 Filter" that prevents physical violations.
     * 
     * @param desiredSpeeds The desired chassis speeds from the outer control loop
     * @param currentStates The current state of each swerve module (from encoders)
     * @param dt The loop period in seconds (typically 0.02 for 50Hz)
     * @return Optimized SwerveModuleStates that respect physical limits
     */
    public SwerveModuleState[] generate(
            ChassisSpeeds desiredSpeeds,
            SwerveModuleState[] currentStates,
            double dt) {
        
        // Step 1: Convert Chassis Speeds to ideal Module States via inverse kinematics
        SwerveModuleState[] desiredStates = kinematics.toSwerveModuleStates(desiredSpeeds);
        
        // Step 2: Optimization Loop - process each module
        for (int i = 0; i < desiredStates.length; i++) {
            desiredStates[i] = optimizeModule(desiredStates[i], currentStates[i], dt);
        }
        
        // Step 3: Desaturate speeds to ensure no wheel exceeds max velocity
        // This maintains the motion vector while respecting physical limits
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, maxDriveVelocityMps);
        
        return desiredStates;
    }
    
    /**
     * Optimizes a single module state through kinematic constraints.
     * 
     * @param desired The desired state for this module
     * @param current The current state of this module
     * @param dt The loop period in seconds
     * @return Optimized module state
     */
    private SwerveModuleState optimizeModule(
            SwerveModuleState desired,
            SwerveModuleState current,
            double dt) {
        
        // Standard WPILib optimization - flip 180° if that's shorter
        desired.optimize(current.angle);
        SwerveModuleState optimized = desired;
        
        // --- 254 KINEMATIC LIMITING LOGIC ---
        
        Rotation2d currentAngle = current.angle;
        Rotation2d targetAngle = optimized.angle;
        
        // Calculate the steering error (shortest path due to optimize)
        double steerErrorRad = targetAngle.minus(currentAngle).getRadians();
        
        // Calculate the maximum feasible rotation in one control loop
        double maxStepRad = maxSteerVelocityRadPerSec * dt;
        
        // Check: Is the error larger than what we can physically achieve?
        if (Math.abs(steerErrorRad) > maxStepRad) {
            // We are "saturated" - the steering motor cannot reach the target in time
            
            // 1. Clamp the angle to the maximum reachable position
            double sign = Math.signum(steerErrorRad);
            Rotation2d feasibleAngle = currentAngle.plus(new Rotation2d(sign * maxStepRad));
            
            // 2. Cosine Scaling ("The Secret Sauce")
            // Scale drive velocity by the cosine of the remaining error
            // Physics: If wheel is 90° off, cos(90°) = 0, so velocity becomes 0
            // This prevents the wheel from "dragging" while it turns
            double remainingError = feasibleAngle.minus(targetAngle).getRadians();
            double errorCos = Math.cos(remainingError);
            
            // If error is > 90 degrees, don't drive backwards - wait for steering
            double scaleFactor = Math.max(0.0, errorCos);
            
            // Apply the kinematic constraints
            optimized = new SwerveModuleState(
                optimized.speedMetersPerSecond * scaleFactor,
                feasibleAngle
            );
        }
        
        return optimized;
    }
    
    /**
     * Creates a SwerveDriveKinematics from module locations.
     * Utility method for creating kinematics from Translation2d arrays.
     * 
     * @param moduleLocations The locations of each swerve module relative to the robot center
     * @return SwerveDriveKinematics instance
     */
    public static SwerveDriveKinematics createKinematics(Translation2d... moduleLocations) {
        return new SwerveDriveKinematics(moduleLocations);
    }
}