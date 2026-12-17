package frc.robot.subsystems.Shooter;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.utils.MotorUtils.UnitsConversion;
import frc.lib.utils.motorSim.ShooterSim;
import frc.robot.Constants.IOConstants;
import frc.robot.Constants.ShooterConstants;

public class ShooterIOSim implements ShooterIO{
    private final ShooterSim rightShooter;
    private final ShooterSim leftShooter;

    public ShooterIOSim(){
        rightShooter = new ShooterSim(
            DCMotor.getFalcon500(ShooterConstants.Sim.NUM_OF_MOTORS),
            ShooterConstants.Sim.GEARING, 
            ShooterConstants.Sim.JKG,
            ShooterConstants.Sim.STD_DEV_VELOCITY
        );

        leftShooter = new ShooterSim(
            DCMotor.getFalcon500(ShooterConstants.Sim.NUM_OF_MOTORS),
            ShooterConstants.Sim.GEARING, 
            ShooterConstants.Sim.JKG,
            ShooterConstants.Sim.STD_DEV_VELOCITY
        );

        rightShooter.setPID(ShooterConstants.Sim.KP, ShooterConstants.Sim.KI, ShooterConstants.Sim.KD);
        rightShooter.setTolerance(ShooterConstants.Sim.TOLERANCE);

        leftShooter.setPID(ShooterConstants.Sim.KP, ShooterConstants.Sim.KI, ShooterConstants.Sim.KD);
        leftShooter.setTolerance(ShooterConstants.Sim.TOLERANCE);
    }

    @Override
    public boolean isRightShootAtSetPoint() {
        return rightShooter.isAtSetPoint();

    }

    @Override
    public void runRightShootVolts(double voltage) {
        rightShooter.setVoltageOutput(voltage);

    }

    @Override
    public void setRightShootPower(double power) {
        rightShooter.setPercentageOutput(power);
    }

    @Override
    public void setRightShootVelocity(double velocity) {
        rightShooter.setVelocity(velocity);

    }
    
    @Override
    public void setLeftShootVelocity(double velocity) {
        leftShooter.setVelocity(velocity);

    }

    @Override
    public void runLeftShootVolts(double voltage) {
        leftShooter.setVoltageOutput(voltage);    

    }

    @Override
    public void setLeftShootPower(double power) {
        leftShooter.setPercentageOutput(power);
    }

    @Override
    public boolean isLeftShootAtSetPoint() {
        return leftShooter.isAtSetPoint();
        
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        rightShooter.updateMotorOutputs(IOConstants.TIME_UPDATE);
        leftShooter.updateMotorOutputs(IOConstants.TIME_UPDATE);

        inputs.isRightShooterMotorConnected = true;
        inputs.isLeftShooterMotorConnected = true;

        inputs.isRightShootAtSetPoint = isRightShootAtSetPoint();
        inputs.isLeftShootAtSetPoint = isLeftShootAtSetPoint();

        inputs.rightPower = UnitsConversion.voltsToPower(rightShooter.getAppliedVoltage());
        inputs.rightCurrentAmps = rightShooter.getSupplyCurrentAmps();
        inputs.rightSetpointVelocity = rightShooter.getSetpoint();
        inputs.rightVoltage = rightShooter.getAppliedVoltage();
        inputs.rightVelocityRPS = rightShooter.getVelocity();

        inputs.leftPower = UnitsConversion.voltsToPower(leftShooter.getAppliedVoltage());
        inputs.leftCurrentAmps = leftShooter.getSupplyCurrentAmps();
        inputs.leftSetpointVelocity = leftShooter.getSetpoint();
        inputs.leftVoltage = leftShooter.getAppliedVoltage();
        inputs.leftVelocityRPS = leftShooter.getVelocity();

    }

}