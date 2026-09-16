package frc.lib.utils.motorSim.motorInputs;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.TalonFX;

import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.BaseMotor;

public class MotorInputs {
    private boolean isMotorConnected = false;

    private double positionRotations = 0;
    private double currentAmps = 0;
    private double velocityRPS = 0;
    private double voltage = 0;
    private double power = 0;

    public void getInputValues(BaseMotor motor) {
        isMotorConnected = true;
        power = UnitsConversion.voltsToPower(motor.getAppliedVoltage());
        voltage = motor.getAppliedVoltage();
        currentAmps = motor.getSupplyCurrentAmps();
        positionRotations = motor.getPosition();
        velocityRPS = motor.getVelocity();

    }

    public void getInputValues(TalonFX motor) {
        power = UnitsConversion.voltsToPower(motor.getMotorVoltage().getValueAsDouble());
        voltage = motor.getMotorVoltage().getValueAsDouble();
        positionRotations = motor.getPosition().getValueAsDouble();
        velocityRPS = motor.getVelocity().getValueAsDouble();
        currentAmps = motor.getSupplyCurrent().getValueAsDouble();

    }

    public void getMotorStatus(boolean isMotorConnected) {
        this.isMotorConnected = isMotorConnected;
    }

    public void recordOutputs(String subsystemName) {
        Logger.recordOutput(subsystemName + "/Is Connected", isMotorConnected);

        Logger.recordOutput(subsystemName + "/Power", power);
        Logger.recordOutput(subsystemName + "/Voltage", voltage);
        Logger.recordOutput(subsystemName + "/Current", currentAmps);
        Logger.recordOutput(subsystemName + "/Position", positionRotations);
        Logger.recordOutput(subsystemName + "/Velocity", velocityRPS);
        
    }
    
}