package frc.lib.utils.motorSim;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.lib.utils.MotorUtils.Clamp;
import frc.lib.utils.MotorUtils.UnitsConversion;

public class ShooterSim implements BaseMotor {
    private FlywheelSim flyWheelMotor;
    private double appliedVolts;
    private final PIDController pidController;

    private boolean isRunningVolts;

    public ShooterSim(DCMotor gearbox, double gearing, double JKG, double stdDevsVelocity) {
        pidController = new PIDController(0, 0, 0);

        flyWheelMotor = new FlywheelSim(LinearSystemId.createFlywheelSystem(gearbox, JKG, gearing), gearbox, stdDevsVelocity);

    }

    public void setPID(double KP, double KI, double KD) {
        pidController.setP(KP);
        pidController.setI(KI);
        pidController.setD(KD);

    }

    @Override
    public void setPercentageOutput(double power) {
        isRunningVolts = true;
        appliedVolts = power * 12;
        flyWheelMotor.setInputVoltage(appliedVolts);
    }

    @Override
    public void setVoltageOutput(double volts) {
        isRunningVolts = true;
        appliedVolts = Clamp.clamp(volts, -12, 12);
        flyWheelMotor.setInputVoltage(appliedVolts);

    }

    @Override
    public double getAppliedVoltage() {
        return appliedVolts;

    }

    @Override
    public double getPosition() {
        return 0;
    }

    public void setVelocity(double veloctiySetPoint) {
        pidController.setSetpoint(UnitsConversion.RPSToRPM(veloctiySetPoint));

    }

    public double getSetpoint() {
        return UnitsConversion.RPMToRPS(pidController.getSetpoint());
        
    }

    @Override
    public double getSupplyCurrentAmps() {
        return flyWheelMotor.getCurrentDrawAmps();

    }

    @Override
    public double getVelocity() {
        return UnitsConversion.RPMToRPS(flyWheelMotor.getAngularVelocityRPM());

    }

    public void setTolerance(double tolerance) {
        pidController.setTolerance(UnitsConversion.RPSToRPM(tolerance));
    }

    public boolean isAtSetPoint() {
        return pidController.atSetpoint();
    }

    @Override
    public void updateMotorOutputs(double updateTime) {
        flyWheelMotor.update(updateTime);

        if(!isRunningVolts) {  
            appliedVolts = pidController.calculate(flyWheelMotor.getAngularVelocityRPM());
            flyWheelMotor.setInputVoltage(appliedVolts); 
        }
        
        pidController.setIntegratorRange(-12, 12);

    }

}
    
