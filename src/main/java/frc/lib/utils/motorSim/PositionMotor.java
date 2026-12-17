package frc.lib.utils.motorSim;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.motorConstants.ControlMethod;


public class PositionMotor implements BaseMotor{
    private final PIDController pidController;
    
    private final DCMotorSim motor;
    
    private ControlMethod controlMethod;

    private double appliedVolts = 0;

    public double minPosition;
    public double maxPosition;
    public double minAngle;
    public double maxAngle;

    public PositionMotor(DCMotor gearbox, double gearing, double JKG, double stdDevPosition, double stdDevsVelocity, 
        double minPosition, double maxPosition, double minAngle, double maxAngle) {
        double[] stdDevs = {stdDevPosition, stdDevsVelocity};

        motor = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, JKG, gearing), gearbox, stdDevs);
        
        pidController = new PIDController(0, 0, 0);

        controlMethod = ControlMethod.VOLTAGE;

        this.minPosition = minPosition;
        this.maxPosition = maxPosition;
        this.minAngle = minAngle;
        this.maxAngle = maxAngle;

        // } else {
        //     this.minAngle = minAngle;
        //     this.maxAngle = maxAngle;    
        // }
        
    }

    @Override
    public void setPercentageOutput(double power) {
        controlMethod = ControlMethod.PERCENTAGE_OUTPUT;
        appliedVolts = UnitsConversion.powerToVolts(power);
        motor.setInputVoltage(appliedVolts);
    }

    @Override
    public void setVoltageOutput(double volts) {
        controlMethod = ControlMethod.VOLTAGE;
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

    public void setPID(double kp, double ki, double kd) {
        pidController.setP(kp);
        pidController.setI(ki);
        pidController.setD(kd);
    }

    public void setTolerance(double positionTolerance) {
        pidController.setTolerance(positionTolerance);
    }

    public void setPosition(double position) {
        controlMethod = ControlMethod.POSITION;
        pidController.setSetpoint(position);
    }

    public void setAngle(double angle) {
        controlMethod = ControlMethod.POSITION;
        pidController.setSetpoint(angleToPosition(angle));
    }

    public boolean isAtSetPoint() {
        return pidController.atSetpoint();
    }
    
    public double getAngle(){
        return positionToAngle(motor.getAngularPositionRotations()); 
    }

    public double angleToRadiansPosition(double angle) {
        return angleToPosition(angle) * 2 * Math.PI;
    }

    public double angleToPosition(double angle) {
        return minPosition + (angle - minAngle) * (maxPosition - minPosition) / (maxAngle - minAngle);
    }

    public double positionToAngle(double position) {
        return minAngle + (position - minPosition) * (maxAngle - minAngle) / (maxPosition - minPosition);
    }

    public double getSetPointRotations() {
        return pidController.getSetpoint();
    }

    public double getSetPointAngle() {
        return positionToAngle(pidController.getSetpoint());
    }

    @Override
    public void updateMotorOutputs(double updateTime) {
        motor.update(updateTime);

        if(controlMethod == ControlMethod.POSITION) {
            appliedVolts = pidController.calculate(getPosition());
            motor.setInputVoltage(appliedVolts);
        }

        // if(positionToAngle(motor.getAngularPositionRotations()) >= maxAngle){
        //     motor.setState(angleToRadiansPosition(maxAngle), motor.getAngularVelocityRadPerSec());
        // }

        // if(positionToAngle(motor.getAngularPositionRotations()) <= minAngle){
        //     motor.setState(angleToRadiansPosition(minAngle), motor.getAngularVelocityRadPerSec());
        // }

    }
    
}