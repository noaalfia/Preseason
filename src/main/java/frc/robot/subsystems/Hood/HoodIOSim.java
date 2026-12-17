package frc.robot.subsystems.Hood;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.utils.motorSim.PositionMotor;
import frc.robot.Constants.IOConstants;
import frc.robot.Constants.HoodConstants;

public class HoodIOSim implements HoodIO{
    private final PositionMotor rightHood;
    private final PositionMotor leftHood;

    public HoodIOSim(){    
        rightHood = new PositionMotor(DCMotor.getFalcon500(HoodConstants.Sim.NUM_OF_MOTORS),
            HoodConstants.Sim.GEARING,
            HoodConstants.Sim.JKG,
            HoodConstants.Sim.STD_DEV_POSITION,
            HoodConstants.Sim.STD_DEVS_VELOCITY,
            HoodConstants.MIN_POSITION,
            HoodConstants.MAX_POSITION,
            HoodConstants.MIN_ANGLE,
            HoodConstants.MAX_ANGLE
        );

        leftHood = new PositionMotor(DCMotor.getFalcon500(HoodConstants.Sim.NUM_OF_MOTORS),
            HoodConstants.Sim.GEARING,
            HoodConstants.Sim.JKG,
            HoodConstants.Sim.STD_DEV_POSITION,
            HoodConstants.Sim.STD_DEVS_VELOCITY,
            HoodConstants.MIN_POSITION,
            HoodConstants.MAX_POSITION,
            HoodConstants.MIN_ANGLE,
            HoodConstants.MAX_ANGLE
        );

        rightHood.setPID(HoodConstants.Sim.KP,HoodConstants.Sim.KI,HoodConstants.Sim.KD);
        leftHood.setPID(HoodConstants.Sim.KP,HoodConstants.Sim.KI,HoodConstants.Sim.KD);

        rightHood.setTolerance(HoodConstants.TOLERANCE);
        leftHood.setTolerance(HoodConstants.TOLERANCE);

    }

    @Override
    public void runRightHoodVolts(double volts) {
        rightHood.setVoltageOutput(volts);

    }

    @Override
    public void runLeftHoodVolts(double volts) {
        leftHood.setVoltageOutput(volts);

    }

    @Override
    public void setRightHoodPosition(double position) {
        rightHood.setPosition(position);

    }

    @Override
    public void setLeftHoodPosition(double position) {
        leftHood.setPosition(position);

    }

    @Override
    public boolean isRightHoodAtSetPoint() {
        return rightHood.isAtSetPoint();

    }
    
    @Override
    public boolean isLeftHoodAtSetPoint() {
        return leftHood.isAtSetPoint();

    }

    @Override
    public void setRightHoodAngle(double angle) {
        rightHood.setAngle(angle);

    }

    @Override
    public void setLeftHoodAngle(double angle) {
        leftHood.setAngle(angle);

    }

    @Override
    public void updateInputs(HoodIOInputs inputs) {
        rightHood.updateMotorOutputs(IOConstants.TIME_UPDATE);

        inputs.rightSetpointRotations = rightHood.getSetPointRotations();
        inputs.rightSupplyCurrentAmps = rightHood.getSupplyCurrentAmps();
        inputs.rightSetpointAngle = rightHood.getSetPointAngle();
        inputs.rightAppliedVolts = rightHood.getAppliedVoltage();
        inputs.rightPositionRotations = rightHood.getPosition();
        inputs.rightIsAtSetPoint = rightHood.isAtSetPoint();
        inputs.rightVelocityRpm = rightHood.getVelocity();
        inputs.rightAngle = rightHood.getAngle();
        inputs.rightTorqueCurrentAmps = 0;

        leftHood.updateMotorOutputs(IOConstants.TIME_UPDATE);

        inputs.leftSetpointRotations = leftHood.getSetPointRotations();
        inputs.leftSupplyCurrentAmps = leftHood.getSupplyCurrentAmps();
        inputs.leftSetpointAngle = leftHood.getSetPointAngle();
        inputs.leftAppliedVolts = leftHood.getAppliedVoltage();
        inputs.leftPositionRotations = leftHood.getPosition();
        inputs.leftIsAtSetPoint = leftHood.isAtSetPoint();
        inputs.leftVelocityRpm = leftHood.getVelocity();
        inputs.leftAngle = leftHood.getAngle();
        inputs.leftTorqueCurrentAmps = 0; 

    }

}
