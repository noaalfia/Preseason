package frc.lib.utils.motorSim.motorInputs;

import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.ArmMotorSim;

public class ArmInputs {
    private boolean isMotorConnected = false;
    
    private double positionRotations = 0;
    private double setPointDegrees = 0;
    private double angleDegrees = 0;
    private double currentAmps = 0;
    private double velocityRPS = 0;
    private double voltage = 0;
    private double power = 0;
    

    public void getInputValues(ArmMotorSim motor) {
        power = UnitsConversion.voltsToPower(motor.getAppliedVoltage());
        currentAmps = motor.getSupplyCurrentAmps();
        positionRotations = motor.getPosition();
        setPointDegrees = motor.getSetPoint();
        voltage = motor.getAppliedVoltage();
        velocityRPS = motor.getVelocity();
        angleDegrees = motor.getAngle();
        isMotorConnected = true;

    }

    public void getInputValues(TalonFX motor, double setPoint, double angle) {
        power = UnitsConversion.voltsToPower(motor.getMotorVoltage().getValueAsDouble());
        positionRotations = motor.getPosition().getValueAsDouble();
        currentAmps = motor.getSupplyCurrent().getValueAsDouble();
        voltage = motor.getMotorVoltage().getValueAsDouble();
        velocityRPS = motor.getVelocity().getValueAsDouble();
        setPointDegrees = setPoint;
        angleDegrees = angle;

    }

    public void getMotorStatus(boolean isMotorConnected) {
        this.isMotorConnected = isMotorConnected;
    }

    public void recordOutputs(String subsystemName) {
        Logger.recordOutput(subsystemName + "/Is Connected", isMotorConnected);

        Logger.recordOutput(subsystemName + "/Position", positionRotations);
        Logger.recordOutput(subsystemName + "/Set Point", setPointDegrees);
        Logger.recordOutput(subsystemName + "/Velocity", velocityRPS);
        Logger.recordOutput(subsystemName + "/Current", currentAmps);
        Logger.recordOutput(subsystemName + "/Angle", angleDegrees);
        Logger.recordOutput(subsystemName + "/Voltage", voltage);
        Logger.recordOutput(subsystemName + "/Power", power);
        
    }

}