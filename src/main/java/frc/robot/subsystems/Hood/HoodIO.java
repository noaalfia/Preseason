package frc.robot.subsystems.Hood;

import org.littletonrobotics.junction.AutoLog;

public interface HoodIO {
    
    @AutoLog
    public class HoodIOInputs {
        public double rightSupplyCurrentAmps = 0;
        public double rightPositionRotations = 0;
        public double rightTorqueCurrentAmps = 0;
        public double rightSetpointRotations = 0;
        public double rightSetpointAngle = 0;
        public double rightAppliedVolts = 0;
        public double rightVelocityRpm = 0;
        public double rightAngle = 0;

        public boolean rightIsAtSetPoint = false;
        public boolean rightHoodMotorConnected = true;

        public double leftSupplyCurrentAmps = 0;
        public double leftPositionRotations = 0;
        public double leftTorqueCurrentAmps = 0;
        public double leftSetpointRotations = 0;
        public double leftSetpointAngle = 0;
        public double leftAppliedVolts = 0;
        public double leftVelocityRpm = 0;
        public double leftAngle = 0;

        public boolean leftIsAtSetPoint = false;
        public boolean leftHoodMotorConnected = true;

    }
    
    void setRightHoodPosition(double position);

    void setLeftHoodPosition(double position);

    void runRightHoodVolts(double volts);
    
    void setRightHoodAngle(double angle);
    
    void runLeftHoodVolts(double volts);
    
    void setLeftHoodAngle(double angle);

    boolean isRightHoodAtSetPoint();
    
    boolean isLeftHoodAtSetPoint();

    void updateInputs(HoodIOInputs inputs);
}
