package frc.robot.subsystems.Shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
    
    @AutoLog
    public class ShooterIOInputs {
        public double rightPositionRotations = 0;
        public double rightSetpointVelocity = 0;
        public double rightVelocityRPS = 0;
        public double rightCurrentAmps = 0;
        public double rightVoltage = 0;
        public double rightPower = 0;

        public boolean isRightShootAtSetPoint = false;
        public boolean isRightShooterMotorConnected = false;

        public double rightSlaveVelocityRPS = 0;
        public double rightSlaveCurrentAmps = 0;
        public double rightSlaveVoltage = 0;
        public double rightSlavePower = 0;
        public boolean isRightSlaveMotorConnected = false;

        public double leftPositionRotations = 0;
        public double leftSetpointVelocity = 0;
        public double leftVelocityRPS = 0;
        public double leftCurrentAmps = 0;
        public double leftVoltage = 0;
        public double leftPower = 0;

        public boolean isLeftShootAtSetPoint = false;
        public boolean isLeftShooterMotorConnected = false;

        public double leftSlaveVelocityRPS = 0;
        public double leftSlaveCurrentAmps = 0;
        public double leftSlaveVoltage = 0;
        public double leftSlavePower = 0;
        public boolean isLeftSlaveMotorConnected = false;

    }

    void setRightShootVelocity(double velocity);
    
    void setLeftShootVelocity(double velocity);

    void runRightShootVolts(double voltage);
    
    void runLeftShootVolts(double voltage);
    
    void setRightShootPower(double power);
    
    void setLeftShootPower(double power);

    boolean isRightShootAtSetPoint();
    
    boolean isLeftShootAtSetPoint();
    
    void updateInputs(ShooterIOInputs inputs);

}