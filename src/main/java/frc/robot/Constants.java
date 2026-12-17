// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

import static edu.wpi.first.units.Units.*;

import java.util.List;

import frc.robot.Constants.DToTConstants;
public final class Constants {

    public static final class JoystickConstants {
        public static final int JOYSTICK_PORT = 0;

        public static enum JoystickButtons {
            Square(1),
            Cross(2), 
            Circle(3),
            Triangle(4),
            L1(5),
            R1(6),
            L2(7),
            R2(8),
            Share(9),
            Option(10),
            L3(11),
            R3(12),
            Ps(13),
            TouchPad(14), 
            Mute(15);
    
            int buttonIndex;
    
            JoystickButtons(int buttonIndex) {
                this.buttonIndex = buttonIndex;
            }
        }
    
        public static enum JoystickAxis {
            LeftXAxis(0),
            LeftYAxis(1),
            RightXAxis(2),
            RightYAxis(5);
    
            int axisIndex;
    
            JoystickAxis(int axisIndex) {
                this.axisIndex = axisIndex;
            }
            
        }

    }

    public static final class SetpointGeneratorConstants {
        public static final double MAX_STEER_VELOCITY_RAD_PER_SEC = 12.0;
        public static final double MAX_DRIVE_VELOCITY_MPS = SwerveConstants.MAX_SPEED;    
        public static final double LOOP_PERIOD_SECONDS = 0.02;
    }

    public static final class SwerveConstants {
        public static enum RobotDrivetrain {
            DrivetrainA,
            DrivetrainB;
        };
        public static final RobotDrivetrain CURRENT_DRIVETRAIN = RobotDrivetrain.DrivetrainA; //Change according to the drivetrain.

        public final static double HEADING_CONTROLLER_TOLERANCE = 0.5;

        public static final double HEADING_KP = 6;
        public static final double HEADING_KI = 0;

        public static final double HEADING_KD = 0.0;

        public static PhoenixPIDController getHeadingController(){  
            PhoenixPIDController controller = new PhoenixPIDController(HEADING_KP,HEADING_KI ,HEADING_KD);
            
            controller.enableContinuousInput(-Math.PI, Math.PI);
            controller.setTolerance(Math.toRadians(HEADING_CONTROLLER_TOLERANCE));
            controller.setIZone(Math.toRadians(5));
            return controller;

        }
    
        public final static double MAX_ANGULAR_RATE = RotationsPerSecond.of(1).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity
        public final static double MAX_SPEED = MetersPerSecond.of(5.10).in(MetersPerSecond); // TEST BRANCH: same value as TunerConstantsB.kSpeedAt12Volts, so the drivetrain files are not needed here
        public static final PathConstraints DEFAULT_PATH_CONSTRAINTS = new PathConstraints(3, 2, 5, 4);

        public static double SPEED_MULTIPLIER = 0.5;

    }

    public static final class HybridRunToPoseConstants {
        public static final double TRANSLATION_X_KP = RunToPoseConstants.X_CONTROLLER_KP;
        public static final double TRANSLATION_X_KI = RunToPoseConstants.X_CONTROLLER_KI;
        public static final double TRANSLATION_X_KD = RunToPoseConstants.X_CONTROLLER_KD;
        
        public static final double TRANSLATION_Y_KP = RunToPoseConstants.Y_CONTROLLER_KP;
        public static final double TRANSLATION_Y_KI = RunToPoseConstants.Y_CONTROLLER_KI;
        public static final double TRANSLATION_Y_KD = RunToPoseConstants.Y_CONTROLLER_KD;

        public static final double TRANSLATION_KV = 1.0;
        public static final double TRANSLATION_KA = 0.0;
        public static final double MAX_TRANSLATION_VELOCITY = RunToPoseConstants.MAX_VELOCITY;
        public static final double MAX_TRANSLATION_ACCELERATION = RunToPoseConstants.MAX_ACCELERATION;
        
        public static final double TRANSLATION_X_TOLERANCE = RunToPoseConstants.X_ERROR_TOLERANCE;
        public static final double TRANSLATION_Y_TOLERANCE = RunToPoseConstants.Y_ERROR_TOLERANCE;
        public static final double TRANSLATION_VELOCITY_TOLERANCE = 0.05;

        public static final double ROTATION_KP = RunToPoseConstants.THETA_KP;
        public static final double ROTATION_KI = RunToPoseConstants.THETA_KI;
        public static final double ROTATION_KD = RunToPoseConstants.THETA_KD;

        public static final double ROTATION_KV = 0.5;

        public static final double MAX_ANGULAR_VELOCITY = RunToPoseConstants.MAX_ANGULAR_VELOCITY;  

        public static final double MAX_ANGULAR_ACCELERATION = RunToPoseConstants.MAX_ANGULAR_ACCELERATION;
        public static final double ROTATION_TOLERANCE = Math.toRadians(RunToPoseConstants.THETA_ERROR_TOLERANCE);
        public static final double ROTATION_VELOCITY_TOLERANCE = 0.3;

    }

    public static final class RunToPoseConstants {
        public static final double X_CONTROLLER_KP = 0.8;
        public static final double X_CONTROLLER_KI = 0.03;
        public static final double X_CONTROLLER_KD = 0.001;
        public static final double X_ERROR_TOLERANCE = 0.02; // Relaxed to ~3cm to prevent jitter
        public static final double X_ERROR_PATH_FOLLOW = 0.1;

        public static final double Y_CONTROLLER_KP = 0.8;
        public static final double Y_CONTROLLER_KI = 0.03;
        public static final double Y_CONTROLLER_KD = 0;
        public static final double Y_ERROR_TOLERANCE = 0.03; // Relaxed to ~3cm to prevent jitter
        public static final double Y_ERROR_PATH_FOLLOW = 0.1;
        
        public static final double THETA_KP = 2;
        public static final double THETA_KI = 0.0004;
        public static final double THETA_KD = 0.08;
        public static final double THETA_ERROR_TOLERANCE = 2; // Relaxed to ~2.5 degrees to prevent jitter
        public static final double THETA_ERROR_PATH_FOLLOW = 4;
        public static final double MAX_VELOCITY = 2;
        public static final double MAX_ACCELERATION = 4;
        public static final double MAX_ANGULAR_ACCELERATION = 6;
        public static final double MAX_ANGULAR_VELOCITY = 12;

    }

    public static final class PoseToPointConstants {
        public static final double HEADING_KP = 6.5;
        public static final double HEADING_KI = 0;
        public static final double HEADING_KD = 0.1;
        public static final double HEADING_KS = 0.25; // Static friction compensation (rad/s) — tune empirically
        public static final double TOLERANCE_RAD = Math.toRadians(0.5);
    }

    public static final class IntakeHeadingSnapConstants {
        public static final double HEADING_KP = 2;
        public static final double HEADING_KI = 0.0;
        public static final double HEADING_KD = 0.1;
        public static final double HEADING_KS = 0.25;   
        public static final double TOLERANCE_RAD = Math.toRadians(0.5);
    }


    public static final class IOConstants {
        public static double TIME_UPDATE = 0.02;
        public static double FREQUENCY_HZ = 50.0;

    }

    public static final class VisionConstants {

        public static final int LLIMU_MODE = 0;
        public static final double STD_DEVS_ROTATION_MT2 = Double.POSITIVE_INFINITY;
        public static final double STDDEV_MULTITAG_MULTIPLIER = 0.5;

        public static final String LIMELIGHT_A_NAME = "limelight-gojo";
        public static final String LIMELIGHT_B_NAME = "limelight-yoru";
    }

    public static final class AimConstants {
        public static final double MIN_SHOOTING_DISTANCE = 0.9;
        public static final double MAX_SHOOTING_DISTANCE = 20;

        public static final Translation2d LEFT_FEED_TARGET_POSE = new Translation2d(0.71, 6.67);
        public static final Translation2d RIGHT_FEED_TARGET_POSE = new Translation2d(0.71, 1.39);

    }

    public static final class HoodConstants{
        public static final int RIGHT_ID = 16;
        public static final int LEFT_ID = 10;
        
        public static final double GEAR_RATIO = 300.0; 

        public static final double KP = 1.4;
        public static final double KI = 0.0;
        public static final double KD = 0.002;
        
        public static final InterpolatingDoubleTreeMap HOOD_ANGLE_MAP = new InterpolatingDoubleTreeMap();
        static {
            HOOD_ANGLE_MAP.put(0.0 + 1.0, 70.0);
            HOOD_ANGLE_MAP.put(0.2 + 1.0, 70.0);
            HOOD_ANGLE_MAP.put(0.4 + 1.0, 70.0);
            HOOD_ANGLE_MAP.put(0.6 + 1.0, 70.0);
            HOOD_ANGLE_MAP.put(0.8 + 1.0, 70.0);
            HOOD_ANGLE_MAP.put(1.0 + 1.0, 70.0);
            HOOD_ANGLE_MAP.put(1.2 + 1.0, 70.0);
            HOOD_ANGLE_MAP.put(1.4 + 1.0, 68.0);
            HOOD_ANGLE_MAP.put(1.6 + 1.0, 66.0);
            HOOD_ANGLE_MAP.put(1.8 + 1.0, 65.0);
            HOOD_ANGLE_MAP.put(2.0 + 1.0, 64.0);
            HOOD_ANGLE_MAP.put(2.2 + 1.0, 62.0);
            HOOD_ANGLE_MAP.put(2.4 + 1.0, 61.0);
            HOOD_ANGLE_MAP.put(2.6 + 1.0, 60.0);
            HOOD_ANGLE_MAP.put(2.8 + 1.0, 58.0);
            HOOD_ANGLE_MAP.put(3.0 + 1.0, 56.0);
            HOOD_ANGLE_MAP.put(3.2 + 1.0, 54.0);
            HOOD_ANGLE_MAP.put(3.4 + 1.0, 52.0);
            HOOD_ANGLE_MAP.put(3.6 + 1.0, 51.0);
            HOOD_ANGLE_MAP.put(3.8 + 1.0, 49.0);
            HOOD_ANGLE_MAP.put(4.2 + 1.0, 48.0);

        }

        public static final InterpolatingDoubleTreeMap HOOD_ANGLE_MAP_FEED = new InterpolatingDoubleTreeMap();
        static {
            HOOD_ANGLE_MAP_FEED.put(5.5, 65.0);
            HOOD_ANGLE_MAP_FEED.put(6.0, 55.0);
            HOOD_ANGLE_MAP_FEED.put(6.5, 50.0);
            HOOD_ANGLE_MAP_FEED.put(7.0, 47.0);
            HOOD_ANGLE_MAP_FEED.put(7.5, 45.0);
        }

        public static final double MIN_POSITION = 0;
        public static final double MAX_POSITION = 5.9;

        public static final double MIN_POWER = -0.2;
        public static final double MAX_POWER = 0.2;

        public static final double MIN_ANGLE = 80;
        public static final double MAX_ANGLE = 45;

        public static final double ACCELERATION = 0.01;
        public static final double VELOCITY = 0.0;


        public static final double UP_CLOSE_ANGLE = 70;

        public static final double OFFSET = 0;

        public static final double TOLERANCE = 0.05;

        public static final double STATOR_CURRENT_LIMIT = 120;
        public static final double SUPPLY_CURRENT_LIMIT = 70;
        public static final double SUPPLY_CURRENT_LOWER_LIMIT = 70;
        public static final double FEED_ANGLE = 50;
        public static final double UP_CLOSE_SCORING_ANGLE = 45;

        // SysId configuration
        public static final double SYSID_RAMP_RATE_V_PER_SEC = 0.3;
        public static final double SYSID_MAX_VOLTAGE = 3.0;
        public static final double SYSID_TIMEOUT_SEC = 3.0;
        public static final double PRE_SHOOT_ANGLE_AUTO = 60.0;

        public static final class Sim {
            public static final int NUM_OF_MOTORS = 2;
            public static final double GEARING = 0.5;
            public static final double STD_DEV_POSITION = 0.0;
            public static final double STD_DEVS_VELOCITY = 0.0;
            
            public static final double KP = 0.1;
            public static final double KI = 0;
            public static final double KD = 0.0;
            
            public static final double JKG = 0.0001;
        }
        
    } 

    public static final class IndexerConstants {

        public static final int SPIN_MOTOR_ID = 18;
        public static final int DORITO_MOTOR_ID = 13;
  
        public static final double SPIN_OUTTAKE_POWER = 1.0;
        public static final double SPIN_INTAKE_POWER = 1;
        public static final double SPIN_REST_POWER = 0.0;

        public static final double DORITO_OUTTAKE_POWER = -1.0;
        public static final double DORITO_INTAKE_POWER = -1;
        public static final double DORITO_REST_POWER = 0.0;

        public static final int SHOOTER_INDEXER_ID = 17;
        public static final double SHOOTER_POWER = -1;
        public static final double SHOOTER_REST_POWER = 0.0;

        public static final double STATOR_CURRENT_LIMIT_DORITO = 120;
        public static final double SUPPLY_CURRENT_LIMIT_DORITO = 70;
        public static final double SUPPLY_CURRENT_LOWER_LIMIT_DORITO = 70;

        public static final double STATOR_CURRENT_LIMIT_SPIN = 120;
        public static final double SUPPLY_CURRENT_LIMIT_SPIN = 70;
        public static final double SUPPLY_CURRENT_LOWER_LIMIT_SPIN = 70;

        public static final double STATOR_CURRENT_LIMIT_SHOOTER = 120;
        public static final double SUPPLY_CURRENT_LIMIT_SHOOTER = 70;
        public static final double SUPPLY_CURRENT_LOWER_LIMIT_SHOOTER = 70;

        public static final class Sim {
            public static final double SPIN_STD_DEV_POSITION = 0.0;
            public static final int SPIN_NUM_OF_MOTORS = 1;
            public static final double SPIN_GEARING = 1.0;
            public static final double SPIN_STD_DEV = 0.0;
            public static final double SPIN_JKG = 0.01;

            public static final double DORITO_STD_DEV_POSITION = 0.0;
            public static final int DORITO_NUM_OF_MOTORS = 1;
            public static final double DORITO_GEARING = 1.0;
            public static final double DORITO_STD_DEV = 0.0;
            public static final double DORITO_JKG = 0.01;

        } 

    }

    public static final class IntakeConstants {

        public static final int SPIN_MASTER_MOTOR_ID = 25;
        public static final int SPIN_SLAVE_MOTOR_ID = 23;

        public static final int GATE_MOTOR_ID = 9;

        public static final double OUTTAKE_POWER = -1.0;
        public static final double INTAKE_POWER = 1;
        public static final double REST_POWER = 0.0;

        public static final double CLOSE_POSITION = 0;
        public static final double OPEN_POSITION = -32;

        public static final double MIN_POSITION = -32;   
        public static final double SCORE_CLOSE_POSITION = 4;// for robot B   
        public static final double MAX_POSITION = -1.5; //updated for true robot B

        public static final double MAX_POWER = 1;
        public static final double MIN_POWER = -1;

        public static final double CLOSE_GATE_POWER = 0.25;

        public static final InterpolatingDoubleTreeMap GATE_SPEED_MAP = new InterpolatingDoubleTreeMap();
        static {
            GATE_SPEED_MAP.put(1.0, 0.18);
            GATE_SPEED_MAP.put(5.2, 0.3);
        }

        public static final double MAX_ANGLE = 90.0;
        public static final double START_ANGLE = 0.0;
        public static final double MIN_ANGLE = 0.0;
        public static final double ARM_LENGTH = 2.0;

        public static final double TOLERANCE = 2;

        public static final double KP = 0.2;
        public static final double KD = 0.002;
        public static final double KI = 0.0;

        public static final double STATOR_CURRENT_LIMIT_SPIN = 90;
        public static final double SUPPLY_CURRENT_LIMIT_SPIN = 35;
        public static final double SUPPLY_CURRENT_LOWER_LIMIT_SPIN = 35;

        public static final double STATOR_CURRENT_LIMIT_GATE = 90;
        public static final double SUPPLY_CURRENT_LIMIT_GATE = 10;
        public static final double SUPPLY_CURRENT_LOWER_LIMIT_GATE = 5;

        public static final double STALL_DEBOUNCE_TIME_SEC = 0.2;

        public static final double STALL_VELOCITY_THRESHOLD_RPS = 14;

        public static final double STALL_CURRENT_THRESHOLD_AMPS = 10;

        // SysId configuration
        public static final double SYSID_RAMP_RATE_V_PER_SEC = 0.02;
        public static final double SYSID_MAX_VOLTAGE = 2.0;
        public static final double SYSID_TIMEOUT_SEC = 3.0;

        public static final class Sim {
            public static final double KP = 0.005;
            public static final double KD = 0.002;
            public static final double KI = 0.0;

            public static final double TOLERANCE = 15.0;

            public static final int SPIN_NUM_OF_MOTORS = 1;
            public static final double SPIN_GEARING = 1.0;
            public static final double SPIN_JKG = 0.01;
            public static final double SPIN_STD_DEV_POSITION = 0.0;
            public static final double SPIN_STD_DEV = 0.0;

            public static final int GATE_NUM_OF_MOTORS = 1;
            public static final double GATE_GEARING = 1.0;
            public static final double GATE_JKG = 0.01;
            public static final double GATE_STD_DEV_POSITION = 0.0;
            public static final double GATE_STD_DEV_VELOCITY = 0.0;
            public static final boolean GATE_SIMULATE_GRAVITY = false;

        }
    }

    public static final class ShooterConstants {

        public static final InterpolatingDoubleTreeMap SHOOTER_VELOCITY_MAP = new InterpolatingDoubleTreeMap();
        static {
            SHOOTER_VELOCITY_MAP.put(0.0, ShooterConstants.MIN_VELOCITY);
            SHOOTER_VELOCITY_MAP.put(1.34, 53.0);
            SHOOTER_VELOCITY_MAP.put(1.4, 53.0);
            SHOOTER_VELOCITY_MAP.put(1.5, 53.0);
            SHOOTER_VELOCITY_MAP.put(1.7, 60.0);
            SHOOTER_VELOCITY_MAP.put(1.9, 60.0);
            SHOOTER_VELOCITY_MAP.put(2.1, 60.0);
            SHOOTER_VELOCITY_MAP.put(2.3, 60.0);
            SHOOTER_VELOCITY_MAP.put(2.5, 60.0);
            SHOOTER_VELOCITY_MAP.put(2.7, 60.0);
            SHOOTER_VELOCITY_MAP.put(2.9, 60.0);
            SHOOTER_VELOCITY_MAP.put(3.1, 60.0);
            SHOOTER_VELOCITY_MAP.put(3.3, 63.0);
            SHOOTER_VELOCITY_MAP.put(3.6, 64.0);
            SHOOTER_VELOCITY_MAP.put(3.8, 65.0);
            SHOOTER_VELOCITY_MAP.put(4.0, 66.0);
            SHOOTER_VELOCITY_MAP.put(4.2, 67.0);
            SHOOTER_VELOCITY_MAP.put(4.4, 69.0);
            SHOOTER_VELOCITY_MAP.put(4.6, 70.0);
            SHOOTER_VELOCITY_MAP.put(4.8, 73.0);
            SHOOTER_VELOCITY_MAP.put(5.0, 74.0);
            SHOOTER_VELOCITY_MAP.put(5.2, 77.0);
            SHOOTER_VELOCITY_MAP.put(5.8, ShooterConstants.MAX_VELOCITY);

        }
        public static final int RIGHT_MASTER_ID = 14;
        public static final int RIGHT_SLAVE_ID = 15;

        public static final double RIGHT_KP = 0.035;
        public static final double RIGHT_KI = 0.0;
        public static final double RIGHT_KD = 0.0;

        public static final double LEFT_KP = 0.035;
        public static final double LEFT_KI = 0.0;
        public static final double LEFT_KD = 0.0;

        public static final double RIGHT_TOLERANCE = 4;

        public static final double RIGHT_MAX_POWER = 0.2;
        public static final double RIGHT_MIN_POWER = -0.2;

        public static final double RIGHT_SHOOT_VELOCITY = 55;
        public static final double IDLE_VELOCITY = 20;

        public static final double PRE_SHOOT_AUTO = 42.5;
        public static final double UP_CLOSE_VELOCITY = 55;
        public static final double SHOOT_VELOCITY_HIGH = 66;
        public static final double UP_CLOSE_SCORING_VELOCITY = 44;

        public static final double MIN_VELOCITY = 53;
        public static final double MAX_VELOCITY = 80;

        public static final int LEFT_MASTER_ID = 12;
        public static final int LEFT_SLAVE_ID = 11;

        public static final double LEFT_TOLERANCE = 4;

        public static final double LEFT_MAX_POWER = 0.2;
        public static final double LEFT_MIN_POWER = -0.2;

        public static final double LEFT_SHOOT_VELOCITY = 50;
        public static final double LEFT_IDLE_VELOCITY = 20;
        public static final double STATOR_CURRENT_LIMIT = 120;
        public static final double SUPPLY_CURRENT_LIMIT = 70;
        public static final double SUPPLY_CURRENT_LOWER_LIMIT = 70;
        public static final double FEED_VELOCITY = 25;

        public static final InterpolatingDoubleTreeMap FEED_VELOCITY_MAP = new InterpolatingDoubleTreeMap();
        static {
            FEED_VELOCITY_MAP.put(5.5, 40.0);
            FEED_VELOCITY_MAP.put(6.0, 44.0);
            FEED_VELOCITY_MAP.put(6.5, 48.0);
            FEED_VELOCITY_MAP.put(7.0, 50.0);
            FEED_VELOCITY_MAP.put(7.5, 52.0);
        }

        public static final double KS = 0.009;
        public static final double KV = 0.013;
        public static final double KA = 0.0004;

        // SysId configuration
        public static final double SYSID_RAMP_RATE_V_PER_SEC = 1.0;
        public static final double SYSID_MAX_VOLTAGE = 7.0;

        public static final class Sim {
            public static final int NUM_OF_MOTORS = 2;
            public static final double TOLERANCE = 1;
            public static final double GEARING = 1;

            public static final double STD_DEV_POSITION  = 0.000;
            public static final double STD_DEV_VELOCITY = 0.000;

            public static final double KP = 0.013;
            public static final double KI = 0.01;
            public static final double KD = 0.00;

            public static final double JKG = 0.02;
        }

    }

    public static final class SOTMConstants {
        public static final float HUB_X = 4.03f;
        public static final float HUB_Z = 4.035f;
        public static final float HUB_HEIGHT = 1.83f;
        public static final float HUB_SIZE = 1.19f;
        public static final float HUB_OPENING = 1.06f;

        // Shooter
        public static final float SHOOTER_OFFSET_FORWARD = 0f;
        public static final float SHOOTER_OFFSET_UP = 0.50f;
        public static final float SHOOTER_OFFSET_RIGHT = 0.0f;
        public static final float DEFAULT_FLYWHEEL_VEL = 12.0f;
        public static final float FIRE_RATE = 25.0f;
        public static final float FIRE_COOLDOWN = 1.0f / FIRE_RATE;

        public static final float MIN_HOOD_ANGLE = 45.0f;
        public static final float MAX_HOOD_ANGLE = 80.0f;
        public static final float MIN_FLYWHEEL_VEL = 5.0f;
        public static final float MAX_FLYWHEEL_VEL = 70.0f;

        // Hood angle lookup table (distance from hub wall -> hood angle)
        public static final float[][] ANGLE_TABLE = {
            {0.0f, 80.0f},
            {1.0f, 72.0f},
            {2.5f, 62.0f},
            {4.5f, 55.0f},
            {6.5f, 50.0f},
            {10.0f, 45.0f},
        };

        // Physics
        public static final float GRAVITY = 9.81f;
        public static final float BALL_MASS = 0.22f;
        public static final float BALL_RADIUS = 0.075f;
        public static final float K_DRAG = 0.044f;
        public static final float K_LIFT = 0.073f;
        public static final float PHYSICS_DT = 0.005f;
        public static final float SOLVER_DT = 0.025f;
        public static final float SOLVER_HEIGHT_TOLERANCE = 0.01f;

        // Field
        public static final float FIELD_LENGTH = 16.54f;
        public static final float FIELD_WIDTH = 8.07f;
        public static final float BALL_RESTITUTION = 0.3f;
        public static final int PHYSICS_STEPS_PER_FRAME = 3;

        // Robot
        public static final float ROBOT_SIZE = 0.762f;
        public static final float ROBOT_HEIGHT = 0.5f;
        public static final float ROBOT_MAX_SPEED = 4.0f;
        public static final float ROBOT_ACCEL = 6.0f;
        public static final float ROBOT_FRICTION = 8.0f;

        public static final double FLYWHEEL_RADIUS = 0.0508;
        public static final double FLYWHEEL_GEAR_RATIO = 0.8;

        public static final double POWER_CONSTANT = 1.865;

        // Trajectory prediction constants
        public static final double PREDICTION_DT = 0.02;
        public static final double PREDICTION_MAX_TIME = 2.0;
        public static final int PREDICTION_MAX_POINTS = 50;

        // Trajectory solver constants
        public static final int SOLVER_ITERATION_COUNT = 6;
        public static final double SOLVER_FIXED_ANGLE_DEBUG = 55.0;
    }

    public static final class DToTConstants {

        public static final double HALF_Y_AXIS = 4.1;
        public static final double X_VELOCITY = 2;
        public static final double Y_VELOCITY = 0;
        public static final double TIME_OUT = 2;

        public static final double X_CONTROLLER_KP = 0.35;
        public static final double X_CONTROLLER_KI = 0;
        public static final double X_CONTROLLER_KD = 0;
        public static final double Y_CONTROLLER_KP = 0.35;
        public static final double Y_CONTROLLER_KI = 0;
        public static final double Y_CONTROLLER_KD = 0;
        public static final double THETA_KP = 0.6;
        public static final double THETA_KI = 0;
        public static final double THETA_KD = 0;
        public static final double X_ERROR_TOLERANCE = 0.1;
        public static final double Y_ERROR_TOLERANCE = 0.1;
        public static final double THETA_ERROR_TOLERANCE = 10;
        public static final double MAX_POWER = 0.5;
        public static final double JOYSTICK_DEADBAND = 0.15;
        public static final Translation2d rightAlliance = new Translation2d(13.4, 0.6);
        public static final Translation2d leftAlliance = new Translation2d(13.4, 7.25);
        public static final Translation2d rightNeutral = new Translation2d(10.5, 0.6);
        public static final Translation2d leftNeutral = new Translation2d(10.5, 7.25);

        public static final List<Translation2d> targetPointRed = 
            List.of(
                DToTConstants.leftAlliance, 
                DToTConstants.rightAlliance, 
                DToTConstants.leftNeutral, 
                DToTConstants.rightNeutral
            );

        public static final List<Translation2d> targetPointblue = DToTConstants.targetPointRed.stream().map(p -> new Translation2d(FieldConstants.fieldLength - p.getX(),p.getY())).toList();


    }

}

