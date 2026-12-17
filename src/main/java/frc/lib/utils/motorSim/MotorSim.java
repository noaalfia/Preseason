package frc.lib.utils.motorSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.lib.utils.MotorUtils.UnitsConversion;

public class MotorSim implements BaseMotor {
    private final DCMotorSim motor;

    private double appliedVolts = 0;

    public MotorSim(DCMotor gearbox, double gearing, double JKG, double stdDevPosition, double stdDevsVelocity) {
        double[] stdDevs = {stdDevPosition, stdDevsVelocity};

        motor = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, JKG, gearing), gearbox, stdDevs);
        
    }

    @Override
    public void setPercentageOutput(double power) {
        appliedVolts = UnitsConversion.powerToVolts(power);
        motor.setInputVoltage(appliedVolts);
    }

    @Override
    public void setVoltageOutput(double volts) {
        appliedVolts = volts;
        motor.setInputVoltage(volts);
    }

    @Override
    public double getAppliedVoltage() {
        return appliedVolts;
    }
    
    @Override
    public double getPosition() {
        return motor.getAngularPositionRotations(); 
    }

    @Override
    public double getSupplyCurrentAmps() {
        return motor.getCurrentDrawAmps();
    }

    @Override
    public double getVelocity() {
        return UnitsConversion.RPMToRPS(motor.getAngularVelocityRPM());
    }

    @Override
    public void updateMotorOutputs(double updateTime) {
        motor.update(updateTime);
    }
    
}