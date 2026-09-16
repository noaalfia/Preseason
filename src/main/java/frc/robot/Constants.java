// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import static edu.wpi.first.units.Units.*;


import frc.robot.subsystems.Drivebase.TunerConstantsB;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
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
        public final static double MAX_SPEED = TunerConstantsB.kSpeedAt12Volts.in(MetersPerSecond);
        // public static final PathConstraints DEFAULT_PATH_CONSTRAINTS = new PathConstraints(3, 2, 5, 4);

        public static double SPEED_MULTIPLIER = 0.5;


    }

    public static final class VisionConstants {

        public static final int LLIMU_MODE = 0;
        public static final double STD_DEVS_ROTATION_MT2 = Double.POSITIVE_INFINITY;
        public static final double STDDEV_MULTITAG_MULTIPLIER = 0.5;

        public static final String LIMELIGHT_A_NAME = "limelight-reze";
        public static final String LIMELIGHT_B_NAME = "limelight-yoru";
    }

}

