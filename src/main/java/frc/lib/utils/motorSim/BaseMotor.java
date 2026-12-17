package frc.lib.utils.motorSim;

public interface BaseMotor {
    
    public void setPercentageOutput(double power);

    public void setVoltageOutput(double volts);

    public double getAppliedVoltage();

    public double getPosition();

    public double getSupplyCurrentAmps();

    public double getVelocity();

    public void updateMotorOutputs(double updateTime);
    
}