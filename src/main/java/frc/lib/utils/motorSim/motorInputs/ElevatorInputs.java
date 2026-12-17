package frc.lib.utils.motorSim.motorInputs;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.TalonFX;

import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.ArmMotorSim;
import frc.lib.utils.motorSim.ElevatorMotorSim;

public class ElevatorInputs {
    private boolean isMotorConnected = false;
    
    private double positionRotations = 0;
    private double setPointCM = 0;
    private double heightCM = 0;
    private double currentAmps = 0;
    private double velocityRPS = 0;
    private double voltage = 0;
    private double power = 0;

    public void getInputValues(ElevatorMotorSim motor) {
        power = UnitsConversion.voltsToPower(motor.getAppliedVoltage());
        currentAmps = motor.getSupplyCurrentAmps();
        positionRotations = motor.getPosition();
        voltage = motor.getAppliedVoltage();
        velocityRPS = motor.getVelocity();
        setPointCM = motor.getSetPoint();
        heightCM = motor.getHeightCM();
        isMotorConnected = true;

    }

    public void getInputValues(TalonFX motor, double setPoint, double heightCM) {
        power = UnitsConversion.voltsToPower(motor.getMotorVoltage().getValueAsDouble());
        positionRotations = motor.getPosition().getValueAsDouble();
        currentAmps = motor.getSupplyCurrent().getValueAsDouble();
        voltage = motor.getMotorVoltage().getValueAsDouble();
        velocityRPS = motor.getVelocity().getValueAsDouble();
        setPointCM = setPoint;
        this.heightCM = heightCM;

    }

    public void getMotorStatus(boolean isMotorConnected) {
        this.isMotorConnected = isMotorConnected;
    }

    public void recordOutputs(String subsystemName) {
        Logger.recordOutput(subsystemName + "/Is Connected", isMotorConnected);
        Logger.recordOutput(subsystemName + "/Position", positionRotations);
        Logger.recordOutput(subsystemName + "/Set Point", setPointCM);
        Logger.recordOutput(subsystemName + "/Velocity", velocityRPS);
        Logger.recordOutput(subsystemName + "/Current", currentAmps);
        Logger.recordOutput(subsystemName + "/Height", heightCM);
        Logger.recordOutput(subsystemName + "/Voltage", voltage);
        Logger.recordOutput(subsystemName + "/Power", power);
        
    }
}