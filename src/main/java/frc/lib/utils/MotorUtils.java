package frc.lib.utils;

public class MotorUtils {

    public static final class UnitsConversion {

        private static final double RPM_TO_RPS_MULTIPLIER = 60;
        private static final double POWER_TO_VOLTS_MULTIPLIER = 12;
        private static final double MAX_VOLTS = 12;

        public static double RPMToRPS(double velocityRPM) {
            return velocityRPM / RPM_TO_RPS_MULTIPLIER;
        }

        public static double RPSToRPM(double velocityRPS) {
            return velocityRPS * RPM_TO_RPS_MULTIPLIER;
        }

        public static double metersPerSecondToRotationsPerSecond(double velocity, double radius) {
            double diameter = radius * 2; 
            double circumference = diameter * Math.PI;
            return RPSToRPM(velocity / circumference); 
        }

        public static double powerToVolts(double power) {
            return Clamp.clamp(power * POWER_TO_VOLTS_MULTIPLIER, -MAX_VOLTS, MAX_VOLTS);
        }

        public static double voltsToPower(double volts) {
            return Clamp.clamp(volts / POWER_TO_VOLTS_MULTIPLIER, -MAX_VOLTS, MAX_VOLTS);
        }

    }

    public static final class Clamp {

        public static double clamp(double value, double min, double max) {
            return Math.max(min, Math.min(max, value));
        } 

    }

}